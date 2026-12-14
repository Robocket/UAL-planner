"""Safety/state transitions without ROS or a simulator."""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'PX4_Control'))
from px4_web_control.control import Controller


class ControlTest(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.commands, self.setpoints = [], []
        self.c = Controller(lambda *args: self.commands.append(args),
                            lambda target: self.setpoints.append(list(target)), lambda: self.now)
        self.t = self.c.telemetry
        self.t.valid = self.t.preflight = True
        self.fresh()
        self.c.claim("a")

    def fresh(self):
        self.t.position_at = self.t.status_at = self.t.land_at = self.now

    def advance(self, seconds, heartbeat=True, telemetry=True):
        for _ in range(round(seconds / .05)):
            self.now += .05
            if telemetry:
                self.fresh()
            if heartbeat:
                self.c.heartbeat("a")
            self.c.tick()

    def airborne(self):
        self.c.home = [0, 0, 0]
        self.c.target = [0, 0, -2, 0]
        self.c.operation = "hold"
        self.c.streaming = True
        self.t.armed = True
        self.t.landed = False
        self.t.nav = 14
        self.t.down = -2

    def test_prestream_mode_then_arm_only_after_mode_feedback(self):
        self.c.command("a", {"action": "takeoff", "height": 2})
        self.advance(1.2)
        self.assertGreater(len(self.setpoints), 20)
        self.assertEqual(self.commands, [])
        self.advance(.3)
        self.assertEqual(self.commands[0], (176, 1.0, 6.0))
        self.assertFalse(any(cmd[0] == 400 for cmd in self.commands))
        self.t.nav = 14
        self.advance(1.1)
        self.assertIn((400, 1.0), self.commands)

    def test_invalid_values_and_envelope(self):
        for value in [math.nan, math.inf, True, "2", 0, 11]:
            with self.assertRaises(ValueError):
                self.c.command("a", {"action": "takeoff", "height": value})
        self.airborne()
        with self.assertRaises(ValueError):
            self.c.command("a", {"action": "goto", "north": 19, "east": 19, "height": 2})
        self.assertEqual(self.commands, [])

    def test_only_owner_can_command_or_refresh_lease(self):
        with self.assertRaises(ValueError):
            self.c.claim("b")
        with self.assertRaises(ValueError):
            self.c.command("b", {"action": "takeoff", "height": 2})
        self.now += 3
        self.fresh()
        self.c.heartbeat("b")
        self.c.tick()
        self.assertIsNone(self.c.owner)

    def test_manual_expiry_holds_measured_position(self):
        self.airborne()
        self.t.yaw = math.pi / 2
        self.c.command("a", {"action": "manual", "forward": 1, "right": 0, "up": 0, "yaw": 0, "speed": 1})
        self.advance(.2)
        self.assertGreater(self.c.target[1], .15)
        self.assertAlmostEqual(self.c.target[0], 0)
        self.advance(.2)
        self.assertIsNone(self.c.manual)
        self.assertEqual(self.c.target[:3], [0, 0, -2])

    def test_disconnect_has_no_embedded_emergency_policy(self):
        self.airborne()
        self.c.disconnect("a")
        self.advance(2.9, heartbeat=False)
        self.assertEqual(self.commands, [])
        self.advance(4, heartbeat=False)
        self.assertEqual(self.commands, [])
        self.assertFalse(self.c.emergency.active)

    def test_reconnection_without_emergency_restores_lease(self):
        self.airborne()
        self.c.disconnect("a")
        self.advance(2, heartbeat=False)
        self.c.claim("a")
        self.advance(2)
        self.assertEqual(self.commands, [])

    def test_disconnect_preserves_accepted_takeoff(self):
        self.c.command("a", {"action": "takeoff", "height": 2})
        self.advance(.5)
        self.c.disconnect("a")
        self.advance(1, heartbeat=False)
        self.assertIn((176, 1.0, 6.0), self.commands)
        self.t.nav = 14
        self.advance(1.1, heartbeat=False)
        self.assertIn((400, 1.0), self.commands)
        self.assertTrue(self.c.streaming)

    def test_disconnect_preserves_waypoint_and_stops_only_manual_motion(self):
        self.airborne()
        self.c.command("a", {"action": "goto", "north": 3, "east": 2, "height": 2})
        self.c.disconnect("a")
        self.assertEqual(self.c.operation, "goto")
        self.assertEqual(self.c.target[:3], [3, 2, -2])
        self.c.claim("a")
        self.c.command("a", {"action": "manual", "forward": 1, "right": 0, "up": 0, "yaw": 0, "speed": 1})
        self.c.disconnect("a")
        self.assertIsNone(self.c.manual)
        self.assertEqual(self.c.target[:3], [0, 0, -2])

    def test_telemetry_loss_stops_old_setpoints_and_requests_land(self):
        self.airborne()
        self.advance(1.6, telemetry=False)
        self.assertFalse(self.c.streaming)
        self.assertIn((21,), self.commands)
        count = len(self.setpoints)
        self.advance(1, telemetry=False)
        self.assertEqual(len(self.setpoints), count)

    def test_land_never_sends_airborne_disarm(self):
        self.airborne()
        self.c.command("a", {"action": "land"})
        self.t.nav = 18
        self.advance(3)
        self.assertFalse(self.c.streaming)
        self.assertFalse(any(cmd[0] == 400 for cmd in self.commands))
        self.t.landed = True
        self.t.armed = False
        self.advance(.1)
        self.assertEqual(self.c.operation, "idle")

    def test_ground_mode_reset_enables_repeat_takeoff(self):
        self.t.nav = 14
        self.advance(.1)
        self.assertIn((176, 1.0, 4.0, 3.0), self.commands)

    def test_no_mode_reset_while_airborne(self):
        self.airborne()
        self.c.operation = "error"
        self.c.streaming = False
        self.advance(2)
        self.assertEqual(self.commands, [])


if __name__ == "__main__":
    unittest.main()
