#!/usr/bin/env python3
"""Exercise VINS bringup and lossless odometry routing without a camera/estimator."""
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import uuid

import yaml
import numpy as np

ROOT = Path(__file__).resolve().parents[2]


def main():
    os.environ['ROS_DOMAIN_ID'] = os.environ.get('UAL_VINS_TEST_DOMAIN', '183')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    import rclpy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Image
    from std_msgs.msg import String, Header
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.serialization import serialize_message

    base = ROOT/'sim/runtime/validation'
    base.mkdir(parents=True, exist_ok=True)
    artifacts = Path(tempfile.mkdtemp(prefix='vins-framework-', dir=base))
    shutil.copytree(ROOT/'config/vins', artifacts/'config')
    profile_path = artifacts/'config/profiles/d435_stereo.yaml'
    data = yaml.safe_load(profile_path.read_text())
    prefix = '/vins_test_'+uuid.uuid4().hex[:8]
    data['odometry'].update(input_topic=prefix+'/raw', output_topic=prefix+'/odom', status_topic=prefix+'/status')
    for i, camera in enumerate(data['cameras']):
        camera['image_topic'] = prefix+f'/image{i}'
        camera['camera_info_topic'] = prefix+f'/info{i}'
        transform = np.eye(4); transform[0, 3] = .05*i
        camera['body_T_camera'] = transform.flatten().tolist()
        path = (profile_path.parent/camera['calibration_file']).resolve()
        calibration = yaml.safe_load(path.read_text())
        calibration['projection_parameters'] = dict(fx=400., fy=400., cx=320., cy=240.)
        calibration['distortion_parameters'] = dict.fromkeys(['k1','k2','p1','p2'], 0.)
        path.write_text(yaml.safe_dump(calibration))
    profile_path.write_text(yaml.safe_dump(data))
    command = ['bash', str(ROOT/'scripts/vins.sh'), f'profile:={profile_path}']
    report = {'hardware': False, 'estimator': False, 'checks': []}
    checked = subprocess.run(command, cwd='/tmp', capture_output=True, text=True, timeout=20)
    assert checked.returncode == 0 and '"calibration_ready": false' in checked.stdout, checked.stdout+checked.stderr
    blocked = subprocess.run(command+['mode:=run'], cwd='/tmp', capture_output=True, text=True, timeout=20)
    assert blocked.returncode != 0 and 'Calibration incomplete' in blocked.stdout+blocked.stderr
    report['checks'].append('offline check succeeds; placeholders cannot start an estimator')

    rclpy.init()
    node = rclpy.create_node('ual_vins_framework_test')
    raw = node.create_publisher(Odometry, prefix+'/raw', qos_profile_sensor_data)
    images = [node.create_publisher(Image, c['image_topic'], qos_profile_sensor_data) for c in data['cameras']]
    statuses, output, expected = [], [], {}
    node.create_subscription(String, prefix+'/status', lambda msg: statuses.append(json.loads(msg.data)), 10)
    node.create_subscription(Odometry, prefix+'/odom', lambda msg: output.append(msg), 10)

    def pump(seconds, invalid=False):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            stamp = node.get_clock().now().to_msg()
            for publisher in images:
                publisher.publish(Image(header=Header(
                    stamp=stamp, frame_id='test_optical'), height=480, width=640, encoding='mono8', step=640,
                    data=bytes(480*640)))
            message = Odometry()
            message.header.stamp = stamp
            message.header.frame_id = 'world'; message.child_frame_id = 'body'
            message.pose.pose.position.x = float('nan') if invalid else 1.25
            message.pose.pose.orientation.w = 1.
            message.twist.twist.linear.x = .125
            message.pose.covariance[0] = .042
            message.twist.covariance[0] = .084
            expected[(stamp.sec, stamp.nanosec)] = serialize_message(message)
            raw.publish(message)
            rclpy.spin_once(node, timeout_sec=.02)
            time.sleep(.04)

    def phase(name):
        log = (artifacts/f'{name}.log').open('w')
        process = subprocess.Popen(command+['mode:=monitor'], cwd='/tmp', stdout=log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
        return process, log

    def stop(process, log):
        if process.poll() is None: process.send_signal(signal.SIGINT)
        try: process.wait(timeout=12)
        finally: log.close()

    try:
        process, log = phase('uncalibrated')
        try:
            deadline = time.monotonic()+12
            while time.monotonic()<deadline and not any(s['odometry_rejected'] for s in statuses): pump(.2)
            assert statuses and any(s['odometry_rejected'] for s in statuses), (artifacts/'uncalibrated.log').read_text()
            assert not output
            report['checks'].append('unconfirmed calibration reports input activity but publishes no odometry')
        finally: stop(process, log)
        data['calibration_confirmed'] = True
        profile_path.write_text(yaml.safe_dump(data))
        statuses.clear()
        process, log = phase('calibrated_test_fixture')
        try:
            deadline = time.monotonic()+12
            while time.monotonic()<deadline and not output: pump(.2)
            assert output, (artifacts/'calibrated_test_fixture.log').read_text()
            message = output[0]
            key = (message.header.stamp.sec, message.header.stamp.nanosec)
            assert serialize_message(message) == expected[key]
            report['checks'].append('genuine source odometry is relayed byte-for-byte, including time, frames and covariance')
            pump(1.5, invalid=True)
            assert any(s['odometry_rejected'] and 'non-finite' in s['last_error'] for s in statuses)
            report['checks'].append('invalid source poses are rejected and diagnosed')
        finally: stop(process, log)
        report['passed'] = True
    finally:
        node.destroy_node(); rclpy.try_shutdown()
        (artifacts/'report.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps({**report, 'artifacts': str(artifacts)}, indent=2))


if __name__ == '__main__': main()
