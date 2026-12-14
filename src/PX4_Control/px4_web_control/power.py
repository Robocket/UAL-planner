"""Read-only PX4 thrust/battery telemetry, with explicit validity and freshness."""
import math
import time


def number(value, minimum=0.0, maximum=math.inf):
    if isinstance(value, bool) or not isinstance(value, (float, int)):
        return None
    return float(value) if math.isfinite(value) and minimum <= value <= maximum else None


class PowerTelemetry:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.thrust_at = -math.inf
        self.thrust_percent = None
        self.batteries = {}
        self.thrust_source = "vehicle_thrust_setpoint"

    def thrust(self, xyz):
        # Standard multicopter body FRD thrust is negative Z. This is the
        # controller's normalized demand, NOT RPM, PWM or measured motor power.
        z = number(float(xyz[2]), -1.0, 0.0) if len(xyz) == 3 else None
        self.thrust_percent = round(-100.0*z, 1) if z is not None else None
        self.thrust_at = self.clock()

    def battery(self, msg):
        voltage = number(float(msg.voltage_v))
        if voltage == 0:
            voltage = None
        current = number(float(msg.current_a))
        discharged = number(float(msg.discharged_mah))
        # PX4's stock battery simulator has current=-1 but leaves the unused
        # discharge accumulator at zero. Do not claim it measured zero usage.
        if current is None and discharged == 0:
            discharged = None
        remaining = number(float(msg.remaining), 0.0, 1.0)
        self.batteries[int(msg.id)] = {
            "at": self.clock(), "connected": bool(msg.connected),
            "id": int(msg.id), "priority": int(msg.priority),
            "remaining_percent": round(remaining*100, 1) if remaining is not None else None,
            "voltage_v": round(voltage, 2) if voltage is not None else None,
            "current_a": round(current, 2) if current is not None else None,
            "power_w": round(voltage*current, 1) if voltage is not None and current is not None else None,
            "discharged_mah": round(discharged, 1) if discharged is not None else None,
            "warning": int(msg.warning),
        }

    def state(self, connected, armed):
        now = self.clock()
        thrust = None
        if connected:
            if not armed:
                thrust = 0.0  # fresh vehicle status explicitly reports disarmed
            elif now-self.thrust_at < 1.0:
                thrust = self.thrust_percent
        candidates = [b for b in self.batteries.values()
                      if connected and b['connected'] and now-b['at'] < 3.0]
        selected = min(candidates, key=lambda b: (b['priority'], b['id'])) if candidates else None
        fields = ('id', 'remaining_percent', 'voltage_v', 'current_a', 'power_w', 'discharged_mah', 'warning')
        return {
            "throttle_percent": thrust,
            "throttle_source": "disarmed" if connected and not armed else self.thrust_source,
            "battery": {"available": selected is not None,
                        **{key: selected[key] if selected else None for key in fields}},
        }
