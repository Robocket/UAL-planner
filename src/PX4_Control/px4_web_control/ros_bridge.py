import math

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleCommandAck, VehicleLocalPosition, VehicleStatus, VehicleLandDetected,
                          BatteryStatus, VehicleThrustSetpoint)

from .control import Controller
from .transport import topic_root


def topic(namespace, direction, name, message_type):
    version = getattr(message_type, "MESSAGE_VERSION", 0)
    suffix = f"_v{version}" if version else ""
    return f"{topic_root(namespace)}/fmu/{direction}/{name}{suffix}"


class PX4Bridge(Node):
    def __init__(self, namespace="ual_sim", context=None):
        super().__init__("ual_onboard_flight", context=context)
        self.namespace = namespace
        self.controller = Controller(self.command, self.setpoint)
        self.system_id = 1
        self.reset_counters = None
        self.topics = {}
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.publishers_by_name = {}
        for name, cls in (("offboard_control_mode", OffboardControlMode),
                          ("trajectory_setpoint", TrajectorySetpoint), ("vehicle_command", VehicleCommand)):
            path = topic(namespace, "in", name, cls)
            self.topics[name] = path
            self.publishers_by_name[name] = self.create_publisher(cls, path, qos)
        for name, cls, callback in (("vehicle_local_position", VehicleLocalPosition, self.position),
                                    ("vehicle_status", VehicleStatus, self.status),
                                    ("vehicle_land_detected", VehicleLandDetected, self.land_detected),
                                    ("vehicle_command_ack", VehicleCommandAck, self.ack),
                                    ("battery_status", BatteryStatus, self.controller.power.battery),
                                    ("vehicle_thrust_setpoint", VehicleThrustSetpoint, self.thrust)):
            path = topic(namespace, "out", name, cls)
            self.topics[name] = path
            self.create_subscription(cls, path, callback, qos)
        self.create_timer(0.05, self.controller.tick)

    def thrust(self, msg):
        self.controller.power.thrust(msg.xyz)

    def timestamp(self):
        return self.get_clock().now().nanoseconds // 1000

    def position(self, msg):
        t = self.controller.telemetry
        counters = (msg.xy_reset_counter, msg.z_reset_counter, msg.heading_reset_counter)
        if self.reset_counters is not None:
            self.controller.estimator_reset(self.reset_counters, counters,
                                            msg.delta_xy, msg.delta_z, msg.delta_heading)
        self.reset_counters = counters
        t.valid = bool(msg.xy_valid and msg.z_valid and math.isfinite(msg.heading)
                       and all(math.isfinite(v) for v in (msg.x, msg.y, msg.z)))
        if t.valid:
            t.north, t.east, t.down, t.yaw = msg.x, msg.y, msg.z, msg.heading
            t.speed = math.sqrt(msg.vx ** 2 + msg.vy ** 2 + msg.vz ** 2)
            if not math.isfinite(t.speed):
                t.speed = 0.0
        t.position_at = self.controller.clock()

    def status(self, msg):
        t = self.controller.telemetry
        t.armed = msg.arming_state == 2
        t.nav = msg.nav_state
        t.preflight = msg.pre_flight_checks_pass
        self.system_id = msg.system_id
        t.status_at = self.controller.clock()

    def land_detected(self, msg):
        self.controller.telemetry.landed = msg.landed
        self.controller.telemetry.land_at = self.controller.clock()

    def ack(self, msg):
        if msg.target_system not in (0, 255):
            return
        names = {0: "已接受", 1: "暂时拒绝", 2: "拒绝", 3: "不支持", 4: "失败", 5: "执行中", 6: "取消"}
        self.controller.last_ack = {"command": msg.command, "result": msg.result,
                                    "text": names.get(msg.result, str(msg.result))}
        self.controller.log(f"PX4 ACK · {msg.command} · {names.get(msg.result, msg.result)}",
                            "info" if msg.result in (0, 5) else "warning")

    def command(self, command, param1=0.0, param2=0.0, param3=0.0):
        msg = VehicleCommand()
        msg.timestamp = self.timestamp()
        msg.command = command
        msg.param1, msg.param2 = float(param1), float(param2)
        msg.param3 = float(param3)
        msg.target_system, msg.target_component = self.system_id, 1
        msg.source_system, msg.source_component = 255, 190
        msg.from_external = True
        self.publishers_by_name["vehicle_command"].publish(msg)

    def setpoint(self, target):
        mode = OffboardControlMode()
        mode.timestamp = self.timestamp()
        mode.position = True
        self.publishers_by_name["offboard_control_mode"].publish(mode)
        msg = TrajectorySetpoint()
        msg.timestamp = mode.timestamp
        msg.position = list(map(float, target[:3]))
        msg.velocity = [math.nan] * 3
        msg.acceleration = [math.nan] * 3
        msg.jerk = [math.nan] * 3
        msg.yaw = float(target[3])
        msg.yawspeed = math.nan
        self.publishers_by_name["trajectory_setpoint"].publish(msg)
