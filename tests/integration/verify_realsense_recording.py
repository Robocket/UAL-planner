#!/usr/bin/env python3
"""Verify real rosbag2 storage and Ctrl+C using synthetic D435 topics, no camera."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import uuid

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src/Sensor_Recording'))
from ual_sensor_recording.config import configure
from ual_sensor_recording.recorder import validate_recording


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--infrared', action='store_true', help='Also verify both stereo IR image/info streams')
    args = parser.parse_args()
    os.environ['ROS_DOMAIN_ID'] = os.environ.get('UAL_RECORD_TEST_DOMAIN', '182')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Image, CameraInfo
    from geometry_msgs.msg import TransformStamped
    from tf2_msgs.msg import TFMessage
    import rosbag2_py

    parent = ROOT/'sim/runtime/validation'
    parent.mkdir(parents=True, exist_ok=True)
    artifacts = Path(tempfile.mkdtemp(prefix='d435-recording-', dir=parent))
    namespace = 'record_test_' + uuid.uuid4().hex[:8]
    settings = configure({'output_dir': str(artifacts), 'bag_name': 'timed',
                          'camera_namespace': namespace, 'infrared': str(args.infrared)}, ROOT)
    rclpy.init()
    node = rclpy.create_node('ual_fake_d435')
    publishers = {name: node.create_publisher(Image if kind == 'Image' else CameraInfo,
                                              name, qos_profile_sensor_data)
                  for name, kind in settings.required_topics.items()}
    static = node.create_publisher(TFMessage, '/tf_static', QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
        reliability=ReliabilityPolicy.RELIABLE))
    transform = TransformStamped()
    transform.header.frame_id = 'camera_link'
    transform.child_frame_id = 'camera_color_optical_frame'
    transform.transform.rotation.w = 1.
    static.publish(TFMessage(transforms=[transform]))

    def publish():
        for name, publisher in publishers.items():
            if name.endswith('camera_info'):
                msg = CameraInfo(height=3, width=4)
                msg.k = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
            else:
                color, infrared = '/color/' in name, '/infra' in name
                step = 12 if color else 4 if infrared else 8
                msg = Image(height=3, width=4, encoding='rgb8' if color else 'mono8' if infrared else '16UC1',
                            step=step, data=bytes(step*3))
            msg.header.frame_id = 'camera_color_optical_frame'
            msg.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(msg)
        rclpy.spin_once(node, timeout_sec=0)
        time.sleep(.05)

    def capture(name, *extra, interrupt=False):
        command = ['bash', str(ROOT/'scripts/record_realsense.sh'), 'start_camera:=false',
                   f'infrared:={str(args.infrared).lower()}',
                   f'camera_namespace:={namespace}', f'output_dir:={artifacts}',
                   f'bag_name:={name}', 'startup_timeout:=6', *extra]
        log = artifacts/f'{name}-{uuid.uuid4().hex[:4]}.log'
        with log.open('w') as output:
            process = subprocess.Popen(command, cwd='/tmp', stdout=output, stderr=subprocess.STDOUT,
                                       start_new_session=True)
            first_storage = None
            interrupted = False
            try:
                deadline = time.monotonic() + 25
                while process.poll() is None and time.monotonic() < deadline:
                    publish()
                    subscribed = all(f"Subscribed to topic '{name}'" in log.read_text()
                                     for name in settings.required_topics)
                    if interrupt and subscribed:
                        first_storage = first_storage or time.monotonic()
                        if time.monotonic() - first_storage > 2 and not interrupted:
                            process.send_signal(signal.SIGINT)
                            interrupted = True
                if process.poll() is None:
                    raise TimeoutError(f'Recording did not exit; see {log}')
            finally:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGINT)
                    process.wait(timeout=15)
        return process.returncode, log

    report = {'hardware': False, 'infrared': args.infrared, 'checks': []}
    try:
        code, log = capture('timed', 'duration:=6')
        assert code == 0, log.read_text()
        counts = validate_recording(settings)
        assert counts.get('/tf_static', 0) > 0, 'Latched TF was not recorded'
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=settings.output, storage_id='sqlite3'),
                    rosbag2_py.ConverterOptions('', ''))
        found = False
        while reader.has_next():
            name, data, _stamp = reader.read_next()
            if name == settings.prefix+'/color/image_raw':
                image = deserialize_message(data, Image)
                assert image.width == 4 and image.encoding == 'rgb8' and len(image.data) == 36
                assert image.header.frame_id == 'camera_color_optical_frame'
                found = True
                break
        assert found
        del reader
        report['checks'].append(f'timed capture, all {len(settings.required_topics)} camera streams, raw image data and latched TF')
        code, log = capture('interrupted', 'duration:=0', interrupt=True)
        assert code == 0, log.read_text()
        interrupted = configure({'output_dir': str(artifacts), 'bag_name': 'interrupted_again',
                                 'camera_namespace': namespace, 'infrared': str(args.infrared)}, ROOT)
        from dataclasses import replace
        validate_recording(replace(interrupted, output=str(artifacts/'interrupted')))
        report['checks'].append('Ctrl+C closes SQLite3 and writes readable metadata')
        before = (artifacts/'timed/metadata.yaml').read_bytes()
        code, log = capture('timed', 'duration:=1')
        assert code != 0 and (artifacts/'timed/metadata.yaml').read_bytes() == before
        report['checks'].append('existing recording is never overwritten')
        code, log = capture('missing', 'duration:=1', 'startup_timeout:=1',
                            f'camera_namespace:={namespace}_absent')
        assert code != 0 and not (artifacts/'missing').exists(), log.read_text()
        report['checks'].append('missing camera samples fail without creating an empty bag')
        report['passed'] = True
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        (artifacts/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({**report, 'artifacts': str(artifacts)}, indent=2))


if __name__ == '__main__':
    main()
