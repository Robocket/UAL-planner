"""PX4 MAVLink wire adapter. Local position and setpoints use metres/NED.

No ROS dependency: the existing Controller and independent emergency action
remain the owners of flight policy. This class only translates and ages data.
"""
import math
from types import SimpleNamespace
from .mavlink_parameters import decode as decode_parameter
from .virtual_rc import RC_PARAMETERS


def px4_nav(custom_mode):
    main, sub = (custom_mode >> 16) & 255, (custom_mode >> 24) & 255
    if main == 4:
        return {2: 17, 3: 4, 4: 3, 5: 5, 6: 18}.get(sub, -1)
    return {1: 0, 2: 1, 3: 2, 5: 10, 6: 14, 7: 15}.get(main, -1)


class MAVLinkTransport:
    SOURCE_SYSTEM = 255
    SOURCE_COMPONENT = 190
    # HEARTBEAT is already periodic. Request only telemetry, not parameter writes.
    STREAMS = ((32, 20), (30, 20), (245, 5), (1, 2), (230, 5),
               (331, 10), (147, 2), (83, 5), (74, 5))

    def __init__(self, controller, connection, read_only=False):
        self.controller = controller
        self.connection = connection
        self.read_only = read_only
        self.target = None
        self.heartbeat_at = self.attitude_at = self.estimator_at = -math.inf
        self.odometry_at = self.preflight_at = -math.inf
        self.estimator_flags = 0
        self.position_finite = False
        self.reset_counter = None
        self.boot_ms = None
        self.stream_index = 0
        self.request_at = self.sent_heartbeat_at = -math.inf
        self.counts = {}
        self.last_error = None
        self.flight_commands_sent = self.setpoints_sent = 0
        self.manual_controls_sent = 0
        self.parameters = {}
        self.parameter_index = 0
        self.parameter_request_at = -math.inf
        controller.power.thrust_source = "mavlink_attitude_target"

    def linked(self):
        return self.target is not None and self.controller.clock() - self.heartbeat_at < 3

    def refresh(self):
        c, now = self.controller, self.controller.clock()
        # ESTIMATOR_STATUS: attitude, horizontal position (relative OR absolute),
        # vertical absolute position. Constant-position and GPS-glitch are invalid.
        flags = self.estimator_flags
        estimate = bool(flags & 1 and flags & (8 | 16) and flags & 32
                        and not flags & (128 | 1024))
        c.telemetry.valid = bool(self.linked() and estimate and self.position_finite
                                 and now - self.estimator_at < 2
                                 and now - self.attitude_at < 1
                                 and now - self.odometry_at < 1)
        if now - self.preflight_at >= 2:
            c.telemetry.preflight = False

    def invalidate_origin(self, reason):
        c = self.controller
        had_origin = c.home is not None
        c.home = c.target = None
        c.manual = None
        c.streaming = False
        if had_origin and c.telemetry.armed:
            c.emergency.fallback_land(c, reason)
        elif had_origin:
            c.operation = "error"
            c.log(reason, "warning")

    def receive(self, msg):
        kind = msg.get_type()
        source = (msg.get_srcSystem(), msg.get_srcComponent())
        c, now, t = self.controller, self.controller.clock(), self.controller.telemetry
        if kind == "HEARTBEAT":
            # Bind only to an actual PX4 autopilot, not a GCS/peripheral heartbeat.
            if msg.autopilot != 12 or msg.type in (6, 18, 26, 27):
                return
            if self.target is not None and source != self.target:
                return
            if self.target is None:
                self.target = source
                c.log(f"MAVLink 已连接 PX4 system={source[0]} component={source[1]}")
            self.heartbeat_at = now
            t.armed = bool(msg.base_mode & 128)
            t.nav = px4_nav(msg.custom_mode)
            t.status_at = now
        elif source != self.target:
            return
        elif kind == "LOCAL_POSITION_NED":
            if self.boot_ms is not None and msg.time_boot_ms + 1000 < self.boot_ms:
                # A boot clock wrap after 49 days is also treated conservatively.
                self.invalidate_origin("飞控启动时钟回退，起飞原点失效")
            self.boot_ms = msg.time_boot_ms
            self.position_finite = all(math.isfinite(x) for x in (msg.x, msg.y, msg.z))
            if self.position_finite:
                t.north, t.east, t.down = msg.x, msg.y, msg.z
                speed = math.sqrt(msg.vx**2 + msg.vy**2 + msg.vz**2)
                t.speed = speed if math.isfinite(speed) else 0.0
            t.position_at = now
        elif kind == "ATTITUDE":
            if math.isfinite(msg.yaw):
                t.yaw = msg.yaw
                self.attitude_at = now
            else:
                self.attitude_at = -math.inf
        elif kind == "ESTIMATOR_STATUS":
            self.estimator_flags = msg.flags
            self.estimator_at = now
        elif kind == "ODOMETRY":
            # MAVLink has reset_counter but lacks PX4's reset deltas. Never
            # silently reinterpret the old takeoff point after an EKF reset.
            if self.reset_counter is not None and msg.reset_counter != self.reset_counter:
                self.invalidate_origin("MAVLink 检测到定位重置，缺少重置位移，原点失效并请求降落")
            self.reset_counter = msg.reset_counter
            self.odometry_at = now
        elif kind == "EXTENDED_SYS_STATE":
            if msg.landed_state in (1, 2, 3, 4):
                t.landed = msg.landed_state == 1
                t.land_at = now
        elif kind == "SYS_STATUS":
            # PX4 reports can_arm_mode_flags through the PREARM_CHECK health bit.
            t.preflight = bool(msg.onboard_control_sensors_health & (1 << 28))
            self.preflight_at = now
        elif kind == "BATTERY_STATUS":
            millivolts = [v for v in msg.voltages if v not in (0, 65535)]
            millivolts += [v for v in getattr(msg, "voltages_ext", []) if v not in (0, 65535)]
            voltage = sum(millivolts) / 1000 if millivolts else math.nan
            c.power.battery(SimpleNamespace(
                id=msg.id, priority=msg.id, connected=bool(millivolts), voltage_v=voltage,
                current_a=msg.current_battery / 100 if msg.current_battery >= 0 else math.nan,
                discharged_mah=msg.current_consumed, remaining=msg.battery_remaining / 100,
                warning={0: 0, 1: 0, 2: 1, 3: 2, 4: 3, 5: 4, 6: 6, 7: 7}.get(
                    getattr(msg, "charge_state", 0), 0)))
        elif kind == "ATTITUDE_TARGET":
            if not msg.type_mask & 64 and math.isfinite(msg.thrust):
                c.power.thrust([0.0, 0.0, -msg.thrust])
        elif kind == "COMMAND_ACK":
            if msg.command == 511:  # Telemetry-rate ACK, not an operator flight command.
                return
            if (getattr(msg, "target_system", 0) not in (0, self.SOURCE_SYSTEM)
                    or getattr(msg, "target_component", 0) not in (0, self.SOURCE_COMPONENT)):
                return
            names = {0: "已接受", 1: "暂时拒绝", 2: "拒绝", 3: "不支持", 4: "失败", 5: "执行中", 6: "取消"}
            text = names.get(msg.result, str(msg.result))
            c.last_ack = {"command": msg.command, "result": msg.result, "text": text}
            c.log(f"PX4 MAVLink ACK · {msg.command} · {text}",
                  "info" if msg.result in (0, 5) else "warning")
        elif kind == "STATUSTEXT":
            text = msg.text.decode(errors="replace") if isinstance(msg.text, bytes) else msg.text
            c.log("PX4 · " + text.rstrip("\0"), "warning" if msg.severity <= 4 else "info")
        elif kind == "PARAM_VALUE":
            name = msg.param_id.decode() if isinstance(msg.param_id, bytes) else msg.param_id
            name = name.rstrip('\0')
            if name in RC_PARAMETERS:
                try:
                    self.parameters[name] = decode_parameter(msg.param_value, msg.param_type)
                except ValueError:
                    self.parameters.pop(name, None)
        self.counts[kind] = self.counts.get(kind, 0) + 1
        self.refresh()

    def maintenance(self):
        now = self.controller.clock()
        if now - self.sent_heartbeat_at >= 1:
            # ONBOARD_CONTROLLER / INVALID autopilot. This is not a mode command.
            self.connection.mav.heartbeat_send(18, 8, 0, 0, 4)
            self.sent_heartbeat_at = now
        if self.linked() and now - self.request_at >= .3:
            if self.stream_index < len(self.STREAMS):
                message_id, rate = self.STREAMS[self.stream_index]
                self.connection.mav.command_long_send(*self.target, 511, 0,
                                                       message_id, 1e6 / rate, 0, 0, 0, 0, 0)
                self.stream_index += 1
                self.request_at = now
        if self.linked() and now - self.parameter_request_at >= .5:
            names = list(RC_PARAMETERS)
            self.connection.mav.param_request_read_send(
                *self.target, names[self.parameter_index].encode(), -1)
            self.parameter_index = (self.parameter_index + 1) % len(names)
            self.parameter_request_at = now
        self.refresh()

    def command(self, command, param1=0.0, param2=0.0, param3=0.0):
        if self.read_only or not self.linked():
            return
        self.connection.mav.command_long_send(*self.target, command, 0,
                                              float(param1), float(param2), float(param3), 0, 0, 0, 0)
        self.flight_commands_sent += 1

    def setpoint(self, target):
        if self.read_only or not self.linked() or not self.controller.fresh():
            return
        if len(target) != 4 or not all(math.isfinite(v) for v in target):
            raise ValueError("MAVLink 设定点必须是有限的 NED XYZ / yaw")
        # Ignore velocity, acceleration and yaw rate; use position + yaw only.
        mask = 8 | 16 | 32 | 64 | 128 | 256 | 2048
        boot_ms = (self.boot_ms or 0) & 0xffffffff
        self.connection.mav.set_position_target_local_ned_send(
            boot_ms, *self.target, 1, mask, *map(float, target[:3]),
            0, 0, 0, 0, 0, 0, float(target[3]), 0)
        self.setpoints_sent += 1

    def manual_control(self, axes):
        if self.read_only or not self.linked():
            return
        if len(axes) != 4 or not all(math.isfinite(v) and -1 <= v <= 1 for v in axes):
            raise ValueError('无效虚拟摇杆输入')
        forward, right, up, yaw = axes
        self.connection.mav.manual_control_send(
            self.target[0], round(forward * 1000), round(right * 1000),
            round((up + 1) * 500), round(yaw * 1000), 0)
        self.manual_controls_sent += 1

    def state(self):
        return {"transport": "mavlink", "link_connected": self.linked(),
                "read_only": self.read_only, "target": list(self.target) if self.target else None,
                "heartbeat_age": round(min(999, self.controller.clock() - self.heartbeat_at), 2),
                "estimator_flags": self.estimator_flags, "messages": dict(self.counts),
                "flight_commands_sent": self.flight_commands_sent,
                "setpoints_sent": self.setpoints_sent,
                "manual_controls_sent": self.manual_controls_sent,
                "rc_parameters": dict(self.parameters),
                "error": self.last_error}
