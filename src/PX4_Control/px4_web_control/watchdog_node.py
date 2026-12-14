"""Run on the aircraft, in its local PX4/safety ROS domain."""
import json
import os

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import Empty, String

from .link_watchdog import LinkWatchdog
from .transport import topic_root


class WatchdogNode(Node):
    def __init__(self):
        super().__init__("ual_control_link_watchdog")
        prefix = f'{topic_root(os.environ.get("UAL_NAMESPACE", "ual_sim"))}/safety'
        self.request_pub = self.create_publisher(String, prefix + "/request", 10)
        self.alive_pub = self.create_publisher(Empty, prefix + "/watchdog_alive", 1)
        self.detector = LinkWatchdog(self.emit)
        self.create_subscription(String, prefix + "/status", self.status, 1)
        self.create_timer(0.1, self.tick)

    def status(self, message):
        try:
            status = json.loads(message.data)
            if isinstance(status, dict) and all(k in status for k in ("armed", "connected", "operation", "link_age", "emergency")):
                self.detector.update(status)
        except (ValueError, TypeError):
            pass

    def emit(self, request):
        self.request_pub.publish(String(data=json.dumps(request)))
        self.get_logger().warning(request["reason"])

    def tick(self):
        self.alive_pub.publish(Empty())
        self.detector.tick()


def main():
    os.environ.pop("ROS_LOCALHOST_ONLY", None)
    os.environ.pop("ROS_STATIC_PEERS", None)
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    rclpy.init(args=[], domain_id=int(os.environ.get("UAL_PX4_DOMAIN_ID", "83")))
    node = WatchdogNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
