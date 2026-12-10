"""Aircraft-local MAVLink serial transport for the existing ROS control gateway."""
import os
import time

from rclpy.node import Node

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil

from .control import Controller
from .mavlink_transport import MAVLinkTransport
from .virtual_rc import VirtualRC


class MAVLinkBridge(Node):
    def __init__(self, namespace="ual_sim", context=None):
        super().__init__("ual_onboard_flight", context=context)
        self.namespace = namespace
        self.read_only = os.environ.get("UAL_MAVLINK_READ_ONLY", "0") == "1"
        self.device = os.environ.get("UAL_MAVLINK_DEVICE", "")
        if not self.device:
            raise ValueError("缺少 UAL_MAVLINK_DEVICE；通过 px4_flight.sh start 启动")
        self.baud = int(os.environ.get("UAL_MAVLINK_BAUD", "921600"))
        self.controller = Controller(self.command, self.setpoint)
        self.link = None
        self.retry_at = 0.0
        self.opened_at = 0.0
        self.last_error = None
        self.virtual_rc = VirtualRC(self.controller, lambda: self.link, self.manual_control)
        self.create_timer(.01, self.poll)
        self.create_timer(.05, self.tick_control)

    def tick_control(self):
        if self.virtual_rc.active:
            self.virtual_rc.tick()
        else:
            self.controller.tick()

    def manual_control(self, axes):
        if self.link:
            try:
                self.link.manual_control(axes)
            except OSError as error:
                self.disconnected(error)

    def command(self, *args):
        if self.link:
            try:
                self.link.command(*args)
            except OSError as error:
                self.disconnected(error)

    def setpoint(self, target):
        if self.link:
            try:
                self.link.setpoint(target)
            except OSError as error:
                self.disconnected(error)

    def disconnected(self, error):
        self.last_error = str(error)
        self.controller.telemetry.valid = self.controller.telemetry.preflight = False
        if self.link:
            self.link.connection.close()
            self.link = None
        self.retry_at = time.monotonic() + 1
        self.controller.log("MAVLink 连接中断：" + self.last_error, "warning")

    def poll(self):
        now = time.monotonic()
        if self.link is None:
            if now < self.retry_at:
                return
            try:
                connection = mavutil.mavlink_connection(
                    self.device, baud=self.baud, source_system=255, source_component=190,
                    dialect="common", autoreconnect=False, use_native=False)
                if hasattr(connection.port, "exclusive"):
                    try:
                        connection.port.exclusive = True
                    except OSError:
                        connection.close()
                        raise
                self.link = MAVLinkTransport(self.controller, connection, self.read_only)
                self.opened_at = now
                self.last_error = None
                # After any transport interruption the old local origin cannot
                # be proven unchanged. The emergency action must not reuse it.
                self.link.invalidate_origin("USB 重连，无法确认原点连续性")
            except (OSError, ValueError) as error:
                self.disconnected(error)
                return
        try:
            for _ in range(100):
                msg = self.link.connection.recv_match(blocking=False)
                if msg is None:
                    break
                if msg.get_type() != "BAD_DATA":
                    self.link.receive(msg)
            self.link.maintenance()
            last = self.link.heartbeat_at if self.link.target else self.opened_at
            if now - last > 5:
                self.disconnected(OSError("5 秒未收到 PX4 MAVLink 心跳"))
        except OSError as error:
            self.disconnected(error)

    def bridge_state(self):
        state = self.link.state() if self.link else {
            "transport": "mavlink", "link_connected": False, "read_only": self.read_only}
        return {**state, "device": self.device, "error": self.last_error}

    def destroy_node(self):
        if self.link:
            self.link.connection.close()
        return super().destroy_node()
