"""Onboard link detector; emits generic requests and never publishes PX4 commands."""
import time
import uuid


class LinkWatchdog:
    def __init__(self, emit, clock=time.monotonic, timeout=2.0):
        self.emit, self.clock, self.timeout = emit, clock, timeout
        self.status = None
        self.received_at = -1e9
        self.event_id = None
        self.emitted_at = -1e9

    def update(self, status):
        self.status = status
        self.received_at = self.clock()

    def tick(self):
        s = self.status
        now = self.clock()
        # If the onboard executor itself is unavailable, PX4's own failsafe is
        # responsible. Do not use old state to invent another offboard publisher.
        virtual = bool(s and s.get('virtual_rc', {}).get('active'))
        connected = bool(s and (s.get('bridge', {}).get('link_connected') if virtual else s.get('connected')))
        if not s or now - self.received_at > 1 or not connected:
            return
        if not s["armed"] or s["operation"] == "landing":
            self.event_id = None
            return
        age = s["link_age"] + (now - self.received_at)
        if age <= self.timeout:
            self.event_id = None
            return
        if s["emergency"]["active"]:
            return
        if self.event_id is None:
            self.event_id = uuid.uuid4().hex
        if now - self.emitted_at >= 0.5:
            self.emitted_at = now
            self.emit({"action": "land" if virtual else "return_home_hold", "id": self.event_id,
                       "source": "control_link_watchdog", "reason": "机载端超过 2 秒未收到当前地面发布进程的有效心跳或指令"})
