"""Flight state machine. Coordinates sent to PX4 are local NED, in metres."""
import math
import time
from collections import deque
from dataclasses import dataclass
from .emergency import ReturnHomeHold
from .power import PowerTelemetry


@dataclass
class Telemetry:
    north: float = 0.0
    east: float = 0.0
    down: float = 0.0
    yaw: float = 0.0
    speed: float = 0.0
    valid: bool = False
    armed: bool = False
    landed: bool = True
    preflight: bool = False
    nav: int = 0
    position_at: float = -1e9
    status_at: float = -1e9
    land_at: float = -1e9


class Controller:
    RADIUS = 20.0
    MIN_HEIGHT = 0.5
    MAX_HEIGHT = 10.0
    LEASE_TIMEOUT = 2.0
    MANUAL_TIMEOUT = 0.35

    def __init__(self, send_command, send_setpoint, clock=time.monotonic):
        self.clock = clock
        self.send_command = send_command
        self.send_setpoint = send_setpoint
        self.telemetry = Telemetry()
        self.power = PowerTelemetry(clock)
        self.home = None
        self.target = None
        self.owner = None
        self.heartbeat_at = 0.0
        self.gateway_id = None
        self.gateway_at = -1e9
        self.lost_at = None
        self.manual = None
        self.manual_until = 0.0
        self.operation = "idle"
        self.operation_at = 0.0
        self.last_command_at = -1e9
        self.last_tick = clock()
        self.streaming = False
        self.logs = deque(maxlen=40)
        self.sequence = 0
        self.published = 0
        self.last_ack = None
        self.emergency = ReturnHomeHold()

    def log(self, message, level="info"):
        self.sequence += 1
        self.logs.append({"id": self.sequence, "time": time.strftime("%H:%M:%S"),
                          "message": message, "level": level})

    def fresh(self):
        t = self.telemetry
        now = self.clock()
        return (t.valid and now - t.position_at < 1.0 and now - t.status_at < 1.5
                and now - t.land_at < 1.5)

    def claim(self, client):
        if self.owner not in (None, client):
            raise ValueError("另一个页面正在控制；此页面仅查看遥测")
        self.owner = client
        self.heartbeat_at = self.clock()
        self.lost_at = None
        self.log("控制页面已连接")

    def heartbeat(self, client):
        if self.owner == client:
            self.heartbeat_at = self.clock()

    def bind_gateway(self, gateway):
        """Bind only after an accepted flight command, never from an observer."""
        self.gateway_id = gateway
        self.gateway_at = self.clock()

    def gateway_heartbeat(self, gateway):
        if gateway == self.gateway_id:
            self.gateway_at = self.clock()

    def disconnect(self, client):
        if self.owner != client:
            return
        self.owner = None
        self.lost_at = self.clock()
        if not self.emergency.active and self.manual is not None:
            self.hold()
        self.log("操作页面已断开，释放页面控制权；已接收任务继续执行")

    @staticmethod
    def number(data, key, low, high):
        value = data.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"{key} 必须是数字")
        if not math.isfinite(value) or not low <= value <= high:
            raise ValueError(f"{key} 必须在 {low}～{high} 之间")
        return float(value)

    def height(self):
        return self.home[2] - self.telemetry.down if self.home else 0.0

    def estimator_reset(self, previous, current, delta_xy, delta_z, delta_heading):
        if not self.telemetry.armed or self.home is None or current == previous:
            return
        changes = [(new - old) % 256 for old, new in zip(previous, current)]
        deltas = [*delta_xy, delta_z, delta_heading]
        if any(change > 1 for change in changes) or not all(math.isfinite(value) for value in deltas):
            self.home = None
            self.emergency.fallback_land(self, "定位重置信息不完整，原点失效，转为降落")
            return
        # Apply the same reset deltas PX4 applies to position/yaw setpoints.
        # This keeps the physical takeoff point fixed across EKF frame shifts.
        if changes[0]:
            for i in (0, 1):
                self.home[i] += delta_xy[i]
                if self.target:
                    self.target[i] += delta_xy[i]
        if changes[1]:
            self.home[2] += delta_z
            if self.target:
                self.target[2] += delta_z
        if changes[2] and self.target:
            yaw = self.target[3] + delta_heading
            self.target[3] = math.atan2(math.sin(yaw), math.cos(yaw))
        self.log("已同步 PX4 定位重置，保持原物理起飞点与目标")

    def hold(self):
        self.manual = None
        if self.fresh() and self.telemetry.armed:
            t = self.telemetry
            self.target = [t.north, t.east, t.down, t.yaw]
        if self.operation in ("takeoff", "goto") and self.telemetry.armed:
            self.operation = "hold"

    def land(self, reason="正在降落"):
        self.manual = None
        if self.emergency.active:
            self.emergency.stage = "landing"
        self.operation = "landing"
        self.operation_at = self.clock()
        self.last_command_at = self.clock()
        self.send_command(21)
        self.log(reason)

    def command(self, client, data):
        if client != self.owner:
            raise ValueError("请先取得控制权")
        action = data.get("action")
        if action == "land":
            if not self.telemetry.armed:
                raise ValueError("无人机尚未解锁")
            self.land()
            return
        if self.emergency.active:
            if action == "resume":
                self.emergency.resume(self)
                return
            raise ValueError("应急动作已接管；返原点悬停后请明确接管，或点击降落")
        if action == "resume":
            raise ValueError("当前没有待接管的应急动作")
        if not self.fresh():
            raise ValueError("等待 PX4 有效且实时的位置、飞行状态和着陆状态")
        t = self.telemetry
        if action == "takeoff":
            height = self.number(data, "height", self.MIN_HEIGHT, self.MAX_HEIGHT)
            if t.armed or not t.landed or self.operation not in ("idle", "error"):
                raise ValueError("仅在落地且未解锁时允许起飞")
            if not t.preflight:
                raise ValueError("PX4 起飞前检查尚未通过")
            self.home = [t.north, t.east, t.down]
            self.target = [t.north, t.east, t.down - height, t.yaw]
            self.operation = "takeoff"
            self.operation_at = self.clock()
            self.last_command_at = -1e9
            self.streaming = True
            self.log(f"准备起飞至 {height:.1f} m，建立 Offboard 指令流")
            return
        if not t.armed or t.nav != 14 or self.operation == "landing":
            raise ValueError("移动和悬停要求已解锁且处于 Offboard 模式")
        if action == "hold":
            self.hold()
            self.operation = "hold"
            self.log("保持当前位置")
        elif action == "goto":
            north = self.number(data, "north", -self.RADIUS, self.RADIUS)
            east = self.number(data, "east", -self.RADIUS, self.RADIUS)
            height = self.number(data, "height", self.MIN_HEIGHT, self.MAX_HEIGHT)
            if math.hypot(north, east) > self.RADIUS:
                raise ValueError("目标超出以起飞点为中心的 20 m 范围")
            if self.home is None:
                raise ValueError("缺少本次起飞原点，请先降落")
            self.manual = None
            self.target = [self.home[0] + north, self.home[1] + east,
                           self.home[2] - height, t.yaw]
            self.operation = "goto"
            self.log(f"前往 北 {north:.1f} / 东 {east:.1f} / 高 {height:.1f} m")
        elif action == "manual":
            values = [self.number(data, k, -1, 1) for k in ("forward", "right", "up", "yaw")]
            speed = self.number(data, "speed", 0.2, 2.0)
            if not any(values):
                self.hold()
            else:
                if self.manual is None:
                    self.hold()
                self.manual = (*values, speed)
                self.manual_until = self.clock() + self.MANUAL_TIMEOUT
            self.operation = "hold"
        else:
            raise ValueError("未知指令")

    def tick(self):
        now = self.clock()
        dt = max(0.0, min(now - self.last_tick, 0.1))
        self.last_tick = now
        t = self.telemetry
        if self.owner and now - self.heartbeat_at > self.LEASE_TIMEOUT:
            self.disconnect(self.owner)
        self.emergency.tick(self)
        if self.streaming and not self.fresh():
            self.streaming = False
            self.manual = None
            if t.armed:
                self.emergency.fallback_land(self, "机载 PX4 遥测中断，停止旧设定点并请求降落")
            else:
                self.operation = "error"
                self.log("遥测中断，已取消起飞", "error")
        if self.manual is not None:
            if now >= self.manual_until:
                self.hold()
            elif self.target and self.home:
                f, r, u, yaw, speed = self.manual
                scale = max(1.0, math.hypot(f, r))
                # Bound the lead over measured position so latency cannot accumulate a long move.
                if math.dist(self.target[:3], [t.north, t.east, t.down]) < 1.5:
                    n = self.target[0] + (math.cos(t.yaw) * f - math.sin(t.yaw) * r) * speed * dt / scale
                    e = self.target[1] + (math.sin(t.yaw) * f + math.cos(t.yaw) * r) * speed * dt / scale
                    if math.hypot(n - self.home[0], e - self.home[1]) <= self.RADIUS:
                        self.target[:2] = [n, e]
                    self.target[2] = max(self.home[2] - self.MAX_HEIGHT,
                                         min(self.home[2] - self.MIN_HEIGHT, self.target[2] - u * 0.7 * dt))
                self.target[3] = math.atan2(math.sin(self.target[3] + yaw * 0.6 * dt),
                                           math.cos(self.target[3] + yaw * 0.6 * dt))
        if self.operation == "takeoff":
            if now - self.operation_at > 30 and t.armed:
                self.land("未在 30 秒内到达起飞高度，降落")
            elif t.armed and t.nav == 14:
                if abs(t.down - self.target[2]) < 0.25:
                    self.operation = "hold"
                    self.log("起飞完成，正在悬停")
            elif now - self.operation_at > 15:
                if t.armed:
                    self.land("起飞未完成，降落")
                else:
                    self.streaming = False
                    self.operation = "error"
                    self.log("PX4 未接受起飞，请检查飞控日志及 ACK", "error")
            elif now - self.operation_at > 1.3 and now - self.last_command_at > 1:
                self.last_command_at = now
                if t.nav != 14:
                    self.send_command(176, 1.0, 6.0)
                elif not t.armed:
                    self.send_command(400, 1.0)
        elif self.operation == "landing":
            if t.nav == 18:
                self.streaming = False
            if not t.armed and self.fresh() and t.landed:
                self.streaming = False
                self.operation = "idle"
                self.log("已落地，电机已锁定")
            elif t.nav != 18 and now - self.last_command_at > 1:
                self.last_command_at = now
                self.send_command(21)
                if now - self.operation_at > 5:
                    # Let PX4's Offboard-loss landing fallback take over if NAV_LAND is rejected.
                    self.streaming = False
        elif self.operation in ("hold", "goto"):
            if not t.armed:
                self.streaming = False
                self.operation = "idle"
            elif t.nav != 14:
                self.streaming = False
                self.manual = None
                self.operation = "error"
                self.log("PX4 已退出 Offboard，请查看实际飞行模式", "warning")
            elif self.operation == "goto" and math.dist(self.target[:3], [t.north, t.east, t.down]) < 0.25:
                self.operation = "hold"
                self.log("已到达目标位置")
        # PX4 can restore its intended Offboard mode after landing/disarming.
        # With no stream, that mode fails preflight. Return to auto-loiter on
        # the ground so a subsequent takeoff can pass the normal arming checks.
        if (self.operation in ("idle", "error") and not self.streaming and self.fresh()
                and not t.armed and t.landed and t.nav == 14
                and now - self.last_command_at > 1):
            self.last_command_at = now
            self.send_command(176, 1.0, 4.0, 3.0)
        if self.streaming and self.target and self.fresh():
            self.send_setpoint(self.target)
            self.published += 1

    def state(self):
        t = self.telemetry
        origin = self.home or [t.north, t.east, t.down]
        nav_names = {0: "手动", 2: "位置", 4: "定点", 5: "返航", 14: "Offboard", 17: "自动起飞", 18: "自动降落"}
        link_age = self.clock() - self.gateway_at
        return {"connected": self.fresh(), "armed": t.armed, "landed": t.landed,
                "ready": self.fresh() and t.preflight and not t.armed and t.landed,
                "mode": nav_names.get(t.nav, f"模式 {t.nav}"), "nav": t.nav,
                "operation": self.operation, "north": t.north - origin[0],
                "east": t.east - origin[1], "height": self.height(), "yaw": t.yaw,
                "speed": t.speed, "target": ([self.target[0] - origin[0], self.target[1] - origin[1],
                origin[2] - self.target[2]] if self.target else None),
                "position_age": round(min(999, self.clock() - t.position_at), 2),
                "streaming": self.streaming, "published": self.published,
                "last_ack": self.last_ack, "logs": list(self.logs), "owner": self.owner,
                "link_age": round(min(999, max(0, link_age)), 3), "gateway_id": self.gateway_id,
                "operator_age": round(min(999, max(0, self.clock() - self.heartbeat_at)), 3),
                "emergency": self.emergency.state(),
                "power": self.power.state(self.fresh(), t.armed)}
