"""Observe configured inputs and relay actual valid backend odometry unchanged."""
import argparse
import json
import time

from .guard import OdometryGuard
from .profile import Profile


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, Imu
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', required=True)
    parser.add_argument('--use-sim-time', choices=['true', 'false'])
    args = parser.parse_args()
    profile = Profile(args.profile)
    p = profile.data
    use_sim_time = p['runtime']['use_sim_time'] if args.use_sim_time is None else args.use_sim_time == 'true'

    class Monitor(Node):
        def __init__(self):
            super().__init__('ual_vins_monitor')
            self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, use_sim_time)])
            self.last, self.stamps, self.counts = {}, {}, {}
            self.received = self.published = self.rejected = 0
            self.last_error = 'waiting for backend odometry'
            self.last_accepted_at = -1e9
            self.guard = OdometryGuard(p['odometry'])
            self.last_clock_ns = 0
            self.output = self.create_publisher(Odometry, p['odometry']['output_topic'], 10)
            self.status = self.create_publisher(String, p['odometry']['status_topic'], 1)
            for camera in p['cameras']:
                self.watch(camera['image_topic'], Image)
            if p['imu']['enabled']:
                self.watch(p['imu']['topic'], Imu)
            self.create_subscription(Odometry, p['odometry']['input_topic'], self.odometry, qos_profile_sensor_data)
            self.create_timer(.2, self.report)

        def watch(self, name, message_type):
            self.counts[name] = 0

            def received(message):
                self.last[name] = time.monotonic()
                self.stamps[name] = message.header.stamp.sec*10**9+message.header.stamp.nanosec
                self.counts[name] += 1

            self.create_subscription(message_type, name, received, qos_profile_sensor_data)

        def odometry(self, message):
            self.received += 1
            now = self.get_clock().now().nanoseconds
            if use_sim_time and now < self.last_clock_ns:
                self.guard.last_stamp = 0
            self.last_clock_ns = now
            if profile.pending:
                error = 'calibration not confirmed/configured'
            else:
                error = self.guard.check(message, now)
            if error:
                self.rejected += 1
                self.last_error = error
                return
            # Pass the ORIGINAL message; do not relabel axes, body, time or twist.
            self.output.publish(message)
            self.published += 1
            self.last_accepted_at = time.monotonic()
            self.last_error = ''

        def report(self):
            now = time.monotonic()
            cameras = [self.stamps.get(c['image_topic'], 0) for c in p['cameras']]
            skew = abs(cameras[0]-cameras[1])*1e-9 if len(cameras) == 2 and all(cameras) else None
            inputs = {name: {'count': count,
                             'fresh': now-self.last.get(name, -1e9) <= p['monitor']['input_timeout_sec']}
                      for name, count in self.counts.items()}
            data = {'device': p['name'], 'mode': p['mode'], 'calibration_ready': not profile.pending,
                    'inputs': inputs, 'stereo_skew_sec': skew,
                    'stereo_synchronized': skew is not None and skew <= p['monitor']['stereo_tolerance_sec'],
                    'odometry_received': self.received, 'odometry_published': self.published,
                    'odometry_rejected': self.rejected,
                    'odometry_fresh': now-self.last_accepted_at <= p['odometry']['max_age_sec'],
                    'last_error': self.last_error, 'pending': profile.pending}
            self.status.publish(String(data=json.dumps(data, allow_nan=False)))

    rclpy.init(args=[])
    node = Monitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
