"""Device-profile validation, native config export and lossless pose gating."""
import copy
import importlib.util
from pathlib import Path
import shutil
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/VINS_Bringup'))
from ual_vins_bringup.profile import Profile, matrix
from ual_vins_bringup.render import export_backend
from ual_vins_bringup.guard import OdometryGuard


class ProfileTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.folder = Path(self.tmp.name)
        shutil.copytree(ROOT/'config/vins', self.folder/'vins')
        self.path = self.folder/'vins/profiles/d435_stereo.yaml'

    def tearDown(self):
        self.tmp.cleanup()

    def update(self, callback):
        data = yaml.safe_load(self.path.read_text())
        callback(data)
        self.path.write_text(yaml.safe_dump(data))
        return Profile(self.path)

    def calibrated(self):
        # Synthetic TEST calibration; never written to the checked-in profiles.
        for name in ['d435_left', 'd435_right']:
            path = self.folder/f'vins/calibration/{name}.yaml'
            data = yaml.safe_load(path.read_text())
            data['projection_parameters'] = {'fx': 400., 'fy': 400., 'cx': 320., 'cy': 240.}
            data['distortion_parameters'] = dict.fromkeys(['k1', 'k2', 'p1', 'p2'], 0.)
            path.write_text(yaml.safe_dump(data))
        def configure(p):
            p['calibration_confirmed'] = True
            t = np.eye(4); t[0, 3] = .05
            p['cameras'][1]['body_T_camera'] = t.flatten().tolist()
        return self.update(configure)

    def test_default_is_stereo_without_imu_and_has_explicit_unknown_calibration(self):
        profile = Profile(self.path)
        self.assertEqual(profile.data['mode'], 'stereo')
        self.assertFalse(profile.data['imu']['enabled'])
        self.assertTrue(profile.pending)
        self.assertIn('infra1', profile.data['cameras'][0]['image_topic'])
        self.assertIn('infra2', profile.data['cameras'][1]['image_topic'])
        with self.assertRaises(ValueError): profile.require_ready()

    def test_imu_device_has_separate_template_and_noise_requirements(self):
        profile = Profile(self.folder/'vins/profiles/stereo_imu_template.yaml')
        self.assertTrue(profile.data['imu']['enabled'])
        self.assertIn('imu.acc_n', profile.pending)
        self.assertIsNone(profile.data['driver'])

    def test_confirm_flag_alone_cannot_enable_placeholder_calibration(self):
        profile = self.update(lambda p: p.update(calibration_confirmed=True))
        self.assertTrue(profile.pending)
        output = self.folder/'generated'
        with self.assertRaises(ValueError): export_backend(profile, output)
        self.assertFalse(output.exists())

    @unittest.skipUnless(importlib.util.find_spec('cv2'), 'Requires system OpenCV on ROS target')
    def test_export_is_opencv_readable_and_keeps_topic_and_transform_contract(self):
        import cv2
        profile = self.calibrated()
        native = export_backend(profile, self.folder/'generated')
        fs = cv2.FileStorage(str(native), cv2.FILE_STORAGE_READ)
        try:
            self.assertEqual(fs.getNode('num_of_cam').real(), 2)
            self.assertEqual(fs.getNode('imu').real(), 0)
            self.assertEqual(fs.getNode('image0_topic').string(), profile.data['cameras'][0]['image_topic'])
            self.assertEqual(fs.getNode('body_frame_id').string(), 'body')
            self.assertAlmostEqual(fs.getNode('body_T_cam1').mat()[0, 3], .05)
            self.assertEqual(fs.getNode('cam0_calib').string(), 'cam0.yaml')
        finally: fs.release()
        fs = cv2.FileStorage(str(native.parent/'cam0.yaml'), cv2.FILE_STORAGE_READ)
        try: self.assertEqual(fs.getNode('projection_parameters').getNode('fx').real(), 400)
        finally: fs.release()
        with self.assertRaises(FileExistsError): export_backend(profile, native.parent)

    def test_zero_baseline_and_nonrigid_transform_are_rejected(self):
        self.calibrated()
        with self.assertRaises(ValueError):
            self.update(lambda p: p['cameras'][1].update(body_T_camera=np.eye(4).flatten().tolist()))
        for transform in [np.zeros((4, 4)), np.diag([-1., 1., 1., 1.]), np.eye(3), np.full((4, 4), np.nan)]:
            with self.subTest(transform=transform), self.assertRaises(ValueError): matrix(transform, 'test')

    def test_image_resolution_and_stream_profile_must_agree(self):
        with self.assertRaises(ValueError):
            self.update(lambda p: p['driver']['parameters'].update({'depth_module.infra_profile': '848x480x30'}))

    def test_topic_loops_duplicate_images_and_mode_mismatches_are_rejected(self):
        mutations = [lambda p: p['odometry'].update(output_topic=p['odometry']['input_topic']),
                     lambda p: p['cameras'][1].update(image_topic=p['cameras'][0]['image_topic']),
                     lambda p: p['imu'].update(enabled=True),
                     lambda p: p['odometry'].update(max_age_sec=float('nan'))]
        initial = self.path.read_text()
        for mutation in mutations:
            self.path.write_text(initial)
            with self.subTest(mutation=mutation), self.assertRaises(ValueError): self.update(mutation)


def odometry():
    return NS(header=NS(stamp=NS(sec=100, nanosec=0), frame_id='world'), child_frame_id='body',
              pose=NS(pose=NS(position=NS(x=1., y=2., z=3.), orientation=NS(x=0., y=0., z=0., w=1.)), covariance=[0.]*36),
              twist=NS(twist=NS(linear=NS(x=.1, y=.2, z=.3), angular=NS(x=0., y=0., z=0.)), covariance=[0.]*36))


class GuardTests(unittest.TestCase):
    def setUp(self):
        self.guard = OdometryGuard({'world_frame': 'world', 'body_frame': 'body',
                                    'max_age_sec': .5, 'future_tolerance_sec': .05})

    def test_valid_pose_is_checked_without_rewriting_metadata_or_covariance(self):
        message = odometry(); before = copy.deepcopy(message)
        self.assertIsNone(self.guard.check(message, 100_000_000_000))
        self.assertEqual(message, before)
        self.assertIsNotNone(self.guard.check(message, 100_000_000_000))

    def test_stale_future_wrong_frame_and_invalid_orientation_are_rejected(self):
        mutations = [lambda m: setattr(m.header, 'frame_id', 'map'),
                     lambda m: setattr(m, 'child_frame_id', 'camera'),
                     lambda m: setattr(m.header.stamp, 'sec', 99),
                     lambda m: setattr(m.header.stamp, 'sec', 101),
                     lambda m: setattr(m.header.stamp, 'sec', 0),
                     lambda m: setattr(m.pose.pose.orientation, 'w', 0.),
                     lambda m: setattr(m.pose.pose.position, 'x', float('nan'))]
        for mutation in mutations:
            message = odometry(); mutation(message)
            with self.subTest(mutation=mutation): self.assertIsNotNone(self.guard.check(message, 100_000_000_000))
        self.assertEqual(self.guard.last_stamp, 0)


if __name__ == '__main__': unittest.main()
