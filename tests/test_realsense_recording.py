"""Recording configuration and preservation of existing capture data."""
from pathlib import Path
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/Sensor_Recording'))
from ual_sensor_recording.config import configure
from ual_sensor_recording.recorder import record, validate_recording


class RecordingTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)

    def tearDown(self):
        self.tmp.cleanup()

    def settings(self, **kwargs):
        return configure({'bag_name': 'sample', **kwargs}, self.root)

    def test_default_topics_and_relative_output_belong_to_checkout(self):
        settings = self.settings()
        self.assertEqual(settings.output, str(self.root/'data/recordings/sample'))
        self.assertEqual(len(settings.required_topics), 6)
        self.assertEqual(settings.required_topics['/camera/camera/color/image_raw'], 'Image')
        self.assertIn('/camera/camera/aligned_depth_to_color/camera_info', settings.topics)
        self.assertIn('/tf_static', settings.topics)
        self.assertFalse(any('imu' in name for name in settings.topics))
        self.assertFalse((self.root/'data').exists())

    def test_namespace_and_optional_streams_match_driver_topic_names(self):
        settings = self.settings(camera_namespace='/robot/front/', camera_name='d435',
                                 align_depth='false', pointcloud='true')
        self.assertEqual(settings.prefix, '/robot/front/d435')
        self.assertEqual(len(settings.required_topics), 5)
        self.assertIn('/robot/front/d435/depth/color/points', settings.required_topics)
        self.assertFalse(any('aligned_depth' in name for name in settings.topics))
        self.assertEqual(self.settings(camera_namespace='').prefix, '/camera')

    def test_stereo_vins_recording_includes_both_infrared_streams_and_intrinsics(self):
        settings = self.settings(infrared='true')
        self.assertEqual(len(settings.required_topics), 10)
        for side in ['infra1', 'infra2']:
            self.assertIn(f'/camera/camera/{side}/image_rect_raw', settings.required_topics)
            self.assertIn(f'/camera/camera/{side}/camera_info', settings.required_topics)

    def test_extra_topics_are_validated_and_deduplicated(self):
        settings = self.settings(extra_topics='["/livox/lidar/points", "/tf_static"]')
        self.assertIn('/livox/lidar/points', settings.topics)
        self.assertEqual(settings.topics.count('/tf_static'), 1)
        for extra in ['"/test"', '[1]', '["relative"]', '["/a//b"]', '["/a/"]', '["/1node"]']:
            with self.subTest(extra=extra), self.assertRaises(ValueError):
                self.settings(extra_topics=extra)

    def test_bad_boolean_names_profiles_and_durations_are_rejected(self):
        for options in [{'align_depth': 'maybe'}, {'camera_name': 'a/b'},
                        {'camera_namespace': 'a//b'}, {'color_profile': '0x480x30'},
                        {'depth_profile': '640x480'}, {'duration': '-1'},
                        {'duration': 'nan'}, {'duration': 'inf'}, {'startup_timeout': '0'},
                        {'startup_timeout': 'nan'}, {'startup_timeout': 'inf'}]:
            with self.subTest(options=options), self.assertRaises(ValueError):
                self.settings(**options)

    def test_serial_string_and_profile_normalization(self):
        settings = self.settings(serial_no='001234', color_profile='640,480,30')
        self.assertEqual(settings.serial_no, '001234')
        self.assertEqual(settings.color_profile, '640x480x30')

    def test_bag_name_cannot_escape_output_directory(self):
        for name in ['.', '..', '../bag', '/tmp/bag', 'folder\\bag']:
            with self.subTest(name=name), self.assertRaises(ValueError):
                self.settings(bag_name=name)

    def test_existing_recording_is_rejected_before_any_camera_work(self):
        settings = self.settings()
        Path(settings.output).mkdir(parents=True)
        (Path(settings.output)/'keep.txt').write_text('existing capture')
        with self.assertRaises(FileExistsError):
            self.settings()
        with patch('ual_sensor_recording.recorder.wait_for_camera') as waiter:
            with self.assertRaises(FileExistsError):
                record(settings, threading.Event())
            waiter.assert_not_called()
        self.assertEqual((Path(settings.output)/'keep.txt').read_text(), 'existing capture')

    def test_cancel_before_frames_does_not_create_an_empty_bag(self):
        settings = self.settings()
        with patch('ual_sensor_recording.recorder.wait_for_camera', return_value=False):
            record(settings, threading.Event())
        self.assertFalse(Path(settings.output).parent.exists())

    def test_final_validation_rejects_empty_and_partial_camera_recordings(self):
        import yaml
        settings = self.settings()
        output = Path(settings.output)
        output.mkdir(parents=True)
        with self.assertRaises(RuntimeError):
            validate_recording(settings)
        entries = [{'topic_metadata': {'name': name}, 'message_count': 3}
                   for name in settings.required_topics]
        info = {'rosbag2_bagfile_information': {'topics_with_message_count': entries}}
        metadata = output/'metadata.yaml'
        metadata.write_text(yaml.safe_dump(info))
        self.assertEqual(len(validate_recording(settings)), 6)
        entries[0]['message_count'] = 0
        metadata.write_text(yaml.safe_dump(info))
        with self.assertRaises(RuntimeError):
            validate_recording(settings)


if __name__ == '__main__':
    unittest.main()
