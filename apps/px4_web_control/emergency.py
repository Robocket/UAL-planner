"""Reusable onboard emergency action. No network or link-monitor dependencies."""
import math


class ReturnHomeHold:
    def __init__(self):
        self.active = False
        self.stage = "inactive"
        self.source = ""
        self.reason = ""
        self.started_at = 0.0
        self.settled_at = None
        self.seen_ids = []

    def request(self, control, source, reason, event_id):
        if event_id in self.seen_ids or self.active:
            return "应急动作已激活，保持当前执行状态"
        self.seen_ids = (self.seen_ids + [event_id])[-100:]
        if not control.telemetry.armed:
            return "无人机未解锁，无需返航"
        if control.operation == "landing" or control.telemetry.nav == 18:
            return "正在降落，保持降落流程"
        self.active = True
        self.source, self.reason = source, reason
        self.started_at = control.clock()
        self.settled_at = None
        control.manual = None
        if not control.fresh() or control.home is None:
            self.fallback_land(control, "位置或起飞原点不可用，无法执行返原点悬停")
            return self.reason
        if control.telemetry.nav != 14:
            self.stage = "px4_override"
            control.streaming = False
            control.operation = "emergency_override"
            control.log("应急请求已记录，PX4 已在其他模式，保留飞控接管", "warning")
            return "保留 PX4 当前模式"
        t = control.telemetry
        # Keep the altitude at activation; enforce the existing 0.5 m minimum.
        down = min(t.down, control.home[2] - control.MIN_HEIGHT)
        control.target = [control.home[0], control.home[1], down, t.yaw]
        control.streaming = True
        control.operation = "emergency_return"
        self.stage = "returning"
        control.log(f"应急返原点悬停：{source} · {reason}", "warning")
        return "已接管，返回本次起飞点上方并悬停"

    def fallback_land(self, control, reason):
        self.active = True
        self.stage = "landing"
        self.reason = reason
        control.streaming = False
        control.land(reason)

    def tick(self, control):
        if not self.active:
            return
        t = control.telemetry
        if control.fresh() and not t.armed and t.landed:
            self.active = False
            self.stage = "inactive"
            return
        if self.stage not in ("returning", "holding", "failed_hold"):
            return
        if not control.fresh() or control.home is None:
            self.fallback_land(control, "应急过程中位置或起飞原点失效，转为降落")
            return
        if t.nav != 14:
            control.streaming = False
            control.operation = "emergency_override"
            self.stage = "px4_override"
            control.log("PX4 接管应急过程，停止 Offboard 设定点", "warning")
            return
        if self.stage != "returning":
            return
        near = math.hypot(t.north - control.home[0], t.east - control.home[1]) <= 0.5
        settled = near and abs(t.down - control.target[2]) <= 0.3 and t.speed <= 0.3
        if settled:
            if self.settled_at is None:
                self.settled_at = control.clock()
            if control.clock() - self.settled_at >= 1.0:
                self.stage = "holding"
                control.operation = "emergency_hold"
                control.log("已返回起飞点 0.5 m 范围内，保持悬停，等待明确接管")
        else:
            self.settled_at = None
        if self.stage == "returning" and control.clock() - self.started_at > 60:
            control.hold()
            self.stage = "failed_hold"
            control.operation = "emergency_failed_hold"
            control.log("60 秒内未完成返原点，保持当前位置，等待接管", "error")

    def resume(self, control):
        if self.stage not in ("holding", "failed_hold") or not control.fresh() or control.telemetry.nav != 14:
            raise ValueError("应急返回尚未完成，当前只能请求正常降落")
        self.active = False
        self.stage = "inactive"
        control.hold()
        control.operation = "hold"
        control.log("操作员已明确接管，恢复普通控制")

    def state(self):
        return {"active": self.active, "stage": self.stage, "source": self.source, "reason": self.reason}
