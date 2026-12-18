import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'PX4_Control'))
from px4_web_control.control import Controller
from px4_web_control.link_watchdog import LinkWatchdog
from px4_web_control.transport import FreshnessGate


class EmergencyTest(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        self.commands, self.setpoints = [], []
        self.c = Controller(lambda *x: self.commands.append(x),
                            lambda p: self.setpoints.append(list(p)), lambda: self.now)
        self.c.home = [10., 20., 3.]
        self.c.target = [15., 25., -2., .5]
        t = self.c.telemetry
        t.north, t.east, t.down, t.yaw = 15., 25., -2., .5
        t.armed, t.landed, t.valid, t.nav = True, False, True, 14
        self.c.streaming, self.c.operation = True, "hold"
        self.c.claim("browser")
        self.c.bind_gateway("ground")
        self.fresh()

    def fresh(self):
        t = self.c.telemetry
        t.position_at = t.status_at = t.land_at = self.now

    def advance(self, amount):
        for _ in range(round(amount / .05)):
            self.now += .05
            self.fresh()
            self.c.tick()

    def trigger(self):
        return self.c.emergency.request(self.c, "obstacle_monitor", "外部异常", "event1")

    def test_reusable_action_returns_to_captured_home_at_current_height(self):
        self.trigger()
        self.assertEqual(self.c.target, [10., 20., -2., .5])
        self.advance(.5)
        self.assertTrue(self.setpoints)
        self.assertNotIn((21,), self.commands)
        self.assertEqual(self.c.emergency.source, "obstacle_monitor")

    def test_reconnect_cannot_cancel_or_redirect_return(self):
        self.trigger()
        self.c.disconnect("browser")
        self.c.claim("new_browser")
        with self.assertRaises(ValueError):
            self.c.command("new_browser", {"action": "goto", "north": 3, "east": 4, "height": 2})
        with self.assertRaises(ValueError):
            self.c.command("new_browser", {"action": "resume"})
        self.assertEqual(self.c.target[:3], [10., 20., -2.])

    def test_arrival_is_settled_and_holds_until_explicit_resume(self):
        self.trigger()
        self.c.telemetry.north, self.c.telemetry.east = 10.1, 20.1
        self.advance(1.2)
        self.assertEqual(self.c.operation, "emergency_hold")
        self.advance(10)
        self.assertTrue(self.c.telemetry.armed)
        self.assertNotIn((21,), self.commands)
        self.c.claim("new_browser")
        self.c.command("new_browser", {"action": "resume"})
        self.assertFalse(self.c.emergency.active)
        self.assertEqual(self.c.operation, "hold")

    def test_repeated_trigger_does_not_reset_altitude_or_timer(self):
        self.trigger()
        started = self.c.emergency.started_at
        self.advance(3)
        self.c.telemetry.down = -5
        self.c.emergency.request(self.c, "battery_monitor", "other", "event2")
        self.assertEqual(self.c.target[2], -2)
        self.assertEqual(self.c.emergency.started_at, started)

    def test_missing_home_or_position_does_not_fly_to_invented_origin(self):
        self.c.home = None
        self.trigger()
        self.assertEqual(self.c.emergency.stage, "landing")
        self.assertIn((21,), self.commands)
        self.assertFalse(self.c.streaming)

    def test_explicit_land_has_priority(self):
        self.trigger()
        self.c.command("browser", {"action": "land"})
        self.assertEqual(self.c.emergency.stage, "landing")
        self.assertIn((21,), self.commands)

    def test_ground_request_never_arms(self):
        self.c.telemetry.armed = False
        self.c.telemetry.landed = True
        self.trigger()
        self.assertFalse(self.c.emergency.active)
        self.assertEqual(self.commands, [])

    def test_detector_only_emits_request_when_actual_link_stales(self):
        requests = []
        detector = LinkWatchdog(requests.append, lambda: self.now)
        detector.update(self.c.state())
        detector.tick()
        self.assertFalse(requests)
        self.advance(2.2)
        detector.update(self.c.state())
        detector.tick()
        self.assertEqual(requests[0]["action"], "return_home_hold")
        self.assertFalse(self.c.emergency.active)
        self.assertNotIn((21,), self.commands)
        request = requests[0]
        self.c.emergency.request(self.c, request["source"], request["reason"], request["id"])
        self.assertEqual(self.c.operation, "emergency_return")

    def test_other_clients_and_invalid_commands_do_not_refresh_link(self):
        self.now += 1
        self.c.heartbeat("observer")
        with self.assertRaises(ValueError):
            self.c.command("browser", {"action": "invalid"})
        self.assertEqual(self.c.heartbeat_at, 100)
        self.assertEqual(self.c.gateway_at, 100)

    def test_phone_disconnect_does_not_trigger_emergency_with_live_gateway(self):
        requests = []
        detector = LinkWatchdog(requests.append, lambda: self.now)
        self.c.disconnect("browser")
        for _ in range(30):
            self.advance(.4)
            self.c.gateway_heartbeat("ground")
            detector.update(self.c.state())
            detector.tick()
        self.assertIsNone(self.c.owner)
        self.assertFalse(requests)
        self.assertFalse(self.c.emergency.active)

    def test_browser_or_other_gateway_cannot_mask_bound_gateway_failure(self):
        requests = []
        detector = LinkWatchdog(requests.append, lambda: self.now)
        for _ in range(6):
            self.advance(.4)
            self.c.heartbeat("browser")
            self.c.gateway_heartbeat("observer_gateway")
            detector.update(self.c.state())
            detector.tick()
        self.assertEqual(self.c.owner, "browser")
        self.assertTrue(requests)
        self.assertEqual(self.c.gateway_id, "ground")

    def test_new_browser_claim_does_not_rebind_flight_publisher(self):
        self.c.disconnect("browser")
        self.c.claim("new_browser")
        self.c.gateway_heartbeat("other_ground")
        self.assertEqual(self.c.gateway_id, "ground")

    def test_estimator_reset_keeps_physical_home_and_target(self):
        self.trigger()
        self.c.estimator_reset((0, 0, 255), (1, 1, 0), [2, 3], -1, .2)
        self.assertEqual(self.c.home, [12, 23, 2])
        self.assertEqual(self.c.target[:3], [12, 23, -3])
        self.assertAlmostEqual(self.c.target[3], .7)
        self.assertEqual(self.commands, [])

    def test_missed_multiple_resets_invalidates_origin(self):
        self.c.estimator_reset((0, 0, 0), (2, 0, 0), [2, 3], 0, 0)
        self.assertIsNone(self.c.home)
        self.assertIn((21,), self.commands)


class FreshnessTest(unittest.TestCase):
    def setUp(self):
        self.now = 5.
        self.gate = FreshnessGate(lambda: self.now)
        self.packet = {"version": 1, "gateway": "ground", "epoch": self.gate.epoch, "challenge": self.gate.issue(),
                       "client": "a", "seq": 1, "type": "command", "action": "hold"}

    def test_old_packets_after_wifi_recovery_are_rejected(self):
        self.now += 1.1
        self.gate.issue()
        with self.assertRaises(ValueError):
            self.gate.validate(self.packet)

    def test_restart_epoch_replay_and_out_of_order_are_rejected(self):
        self.gate.validate(self.packet)
        with self.assertRaises(ValueError):
            self.gate.validate(self.packet)
        self.packet["seq"] = 2
        self.packet["epoch"] = "previous-boot"
        with self.assertRaises(ValueError):
            self.gate.validate(self.packet)

    def test_public_gateway_cannot_publish_emergency_action(self):
        self.packet["action"] = "return_home_hold"
        with self.assertRaises(ValueError):
            self.gate.validate(self.packet)

    def test_removed_transmitter_actions_cannot_enter_the_aircraft_protocol(self):
        for action in ('rc_enable', 'rc_disable', 'rc_arm', 'rc_disarm',
                       'rc_input', 'rc_center', 'rc_land'):
            with self.subTest(action=action), self.assertRaises(ValueError):
                self.gate.validate({**self.packet, 'action': action})
        self.assertFalse(self.gate.sequences)

    def test_original_position_actions_remain_public(self):
        for action in ('takeoff', 'land', 'hold', 'goto', 'manual', 'resume'):
            with self.subTest(action=action):
                self.packet['seq'] += 1
                self.assertEqual(self.gate.validate({**self.packet, 'action': action}), 'a')

    def test_gateway_heartbeat_requires_process_identity_and_fresh_challenge(self):
        self.packet["type"] = "gateway_heartbeat"
        with self.assertRaises(ValueError):
            self.gate.validate(self.packet)
        self.packet["client"] = "gateway:ground"
        self.gate.validate(self.packet)
        self.packet["seq"] = 2
        self.now += 1.1
        with self.assertRaises(ValueError):
            self.gate.validate(self.packet)


if __name__ == "__main__":
    unittest.main()
