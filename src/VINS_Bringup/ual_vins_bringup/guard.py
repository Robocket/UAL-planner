"""Check odometry without inventing transforms, covariance or sensor samples."""
import math


class OdometryGuard:
    def __init__(self, settings):
        self.settings = settings
        self.last_stamp = 0

    def check(self, message, now_ns):
        s = self.settings
        stamp = message.header.stamp.sec*10**9 + message.header.stamp.nanosec
        if stamp <= 0 or stamp <= self.last_stamp:
            return 'zero, repeated or backwards timestamp'
        if (message.header.frame_id != s['world_frame'] or message.child_frame_id != s['body_frame']):
            return 'odometry frame mismatch'
        age = (now_ns-stamp)*1e-9
        if age > s['max_age_sec'] or age < -s['future_tolerance_sec']:
            return 'stale or future odometry'
        p, q, twist = message.pose.pose.position, message.pose.pose.orientation, message.twist.twist
        values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w,
                  twist.linear.x, twist.linear.y, twist.linear.z,
                  twist.angular.x, twist.angular.y, twist.angular.z,
                  *message.pose.covariance, *message.twist.covariance]
        if not all(math.isfinite(v) for v in values):
            return 'non-finite pose, velocity or covariance'
        if not math.isclose(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w, 1, abs_tol=.01):
            return 'invalid quaternion'
        self.last_stamp = stamp
        return None
