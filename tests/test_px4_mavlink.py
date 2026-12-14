"""Protocol translation and failure handling, without a real aircraft."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'PX4_Control'))
from px4_web_control.control import Controller
from px4_web_control.mavlink_transport import MAVLinkTransport, px4_nav


class Wire:
    def __init__(self):
        self.calls = []

    def __getattr__(self, name):
        return lambda *args: self.calls.append((name, args))


class MAVLinkTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.wire = Wire()
        self.c = Controller(lambda *args: self.link.command(*args),
                            lambda target: self.link.setpoint(target), lambda: self.now)
        self.link = MAVLinkTransport(self.c, SimpleNamespace(mav=self.wire))
        self.message('HEARTBEAT', autopilot=12, type=2, base_mode=0,
                     custom_mode=3 << 16)

    def message(self, kind, source=(1, 1), **fields):
        msg = SimpleNamespace(get_type=lambda: kind, get_srcSystem=lambda: source[0],
                              get_srcComponent=lambda: source[1], **fields)
        self.link.receive(msg)

    def healthy(self):
        self.message('LOCAL_POSITION_NED', time_boot_ms=5000, x=2., y=3., z=-1., vx=0., vy=0., vz=0.)
        self.message('ATTITUDE', yaw=.5)
        self.message('ESTIMATOR_STATUS', flags=1 | 8 | 32)
        self.message('ODOMETRY', reset_counter=0)
        self.message('SYS_STATUS', onboard_control_sensors_health=1 << 28)
        self.message('EXTENDED_SYS_STATE', landed_state=1)

    def test_heartbeat_is_not_valid_position_or_ready(self):
        self.assertTrue(self.link.linked())
        self.assertFalse(self.c.fresh())
        self.assertFalse(self.c.state()['ready'])
        self.assertEqual(self.wire.calls, [])

    def test_accepts_only_bound_px4_autopilot(self):
        self.message('HEARTBEAT', source=(2, 1), autopilot=12, type=2, base_mode=128, custom_mode=6 << 16)
        self.message('LOCAL_POSITION_NED', source=(2, 1), time_boot_ms=1, x=99, y=99, z=99, vx=0, vy=0, vz=0)
        self.assertFalse(self.c.telemetry.armed)
        self.assertEqual(self.link.target, (1, 1))
        self.assertEqual(self.c.telemetry.north, 0)

    def test_finite_position_requires_estimator_attitude_and_reset_monitor(self):
        self.healthy()
        self.assertTrue(self.c.fresh())
        self.assertTrue(self.c.state()['ready'])
        self.assertEqual((self.c.telemetry.north, self.c.telemetry.east, self.c.telemetry.down), (2, 3, -1))
        self.link.odometry_at = -math.inf
        self.link.refresh()
        self.assertFalse(self.c.fresh())

    def test_invalid_estimator_flags_and_stale_telemetry_reject_control(self):
        for flags in (0, 1 | 8, 1 | 8 | 32 | 128, 1 | 8 | 32 | 1024):
            self.healthy()
            self.message('ESTIMATOR_STATUS', flags=flags)
            self.assertFalse(self.c.fresh())
        self.healthy()
        self.now += 2.1
        self.link.refresh()
        self.assertFalse(self.c.fresh())
        self.assertFalse(self.c.telemetry.preflight)

    def test_nav_modes_preserve_controller_states(self):
        self.assertEqual(px4_nav(6 << 16), 14)
        self.assertEqual(px4_nav((4 << 16) | (6 << 24)), 18)
        self.assertEqual(px4_nav((4 << 16) | (3 << 24)), 4)
        self.assertEqual(px4_nav((4 << 16) | (5 << 24)), 5)
        self.assertEqual(px4_nav(99 << 16), -1)

    def test_setpoint_is_local_ned_position_plus_yaw_only(self):
        self.healthy()
        self.link.setpoint([2, 3, -2, .5])
        name, args = self.wire.calls[-1]
        self.assertEqual(name, 'set_position_target_local_ned_send')
        self.assertEqual(args[:5], (5000, 1, 1, 1, 2552))
        self.assertEqual(args[5:8], (2., 3., -2.))
        self.assertEqual(args[8:14], (0, 0, 0, 0, 0, 0))
        self.assertEqual(args[14:], (.5, 0))

    def test_read_only_blocks_all_flight_commands_and_setpoints(self):
        self.healthy()
        self.link.read_only = True
        for args in ((400, 1), (176, 1, 6), (21,)):
            self.link.command(*args)
        self.link.setpoint([0, 0, -2, 0])
        self.assertEqual(self.wire.calls, [])
        self.link.maintenance()
        self.assertEqual([x[0] for x in self.wire.calls], ['heartbeat_send', 'command_long_send'])
        self.assertEqual(self.wire.calls[1][1][2], 511)  # telemetry-rate request only

    def test_stale_link_stops_output(self):
        self.healthy()
        self.now += 4
        self.link.refresh()
        self.link.command(400, 1)
        self.link.setpoint([0, 0, -2, 0])
        self.assertEqual(self.wire.calls, [])

    def test_direction_buttons_still_publish_position_setpoints(self):
        self.healthy()
        self.c.claim('operator')
        self.c.home = [0, 0, 0]
        self.c.target = [2, 3, -1, .5]
        self.c.operation, self.c.streaming = 'hold', True
        self.c.telemetry.armed, self.c.telemetry.nav = True, 14
        self.c.command('operator', {'action': 'manual', 'forward': 1,
                                   'right': 0, 'up': 0, 'yaw': 0, 'speed': 1})
        self.now += .05
        self.healthy()
        self.c.tick()
        self.assertGreater(self.c.target[0], 2)
        self.assertGreater(self.c.target[1], 3)
        self.assertEqual([name for name, _ in self.wire.calls],
                         ['set_position_target_local_ned_send'])
        self.c.command('operator', {'action': 'hold'})
        self.assertIsNone(self.c.manual)
        self.assertEqual(self.c.target[:3], [2, 3, -1])

    def test_removed_transmitter_commands_cannot_change_position_control(self):
        self.healthy()
        self.c.claim('operator')
        for action in ('rc_enable', 'rc_arm', 'rc_input', 'rc_center', 'rc_land'):
            with self.subTest(action=action), self.assertRaises(ValueError):
                self.c.command('operator', {'action': action})
        self.assertEqual(self.wire.calls, [])
        self.assertIsNone(self.c.target)

    def test_command_fields_and_ack_target_filter(self):
        self.link.command(176, 1, 6, 0)
        self.assertEqual(self.wire.calls[-1], ('command_long_send', (1, 1, 176, 0, 1., 6., 0., 0, 0, 0, 0)))
        self.message('COMMAND_ACK', command=176, result=0, target_system=99, target_component=190)
        self.assertIsNone(self.c.last_ack)
        self.message('COMMAND_ACK', command=511, result=0, target_system=255, target_component=190)
        self.assertIsNone(self.c.last_ack)
        self.message('COMMAND_ACK', command=176, result=0, target_system=255, target_component=190)
        self.assertEqual(self.c.last_ack['result'], 0)

    def test_battery_units_unknown_sentinels_and_thrust(self):
        self.message('BATTERY_STATUS', id=0, voltages=[4000, 4000, 4000, 4000, 65535],
                     current_battery=1200, current_consumed=123, battery_remaining=75, charge_state=1)
        self.message('ATTITUDE_TARGET', type_mask=0, thrust=.4)
        state = self.c.power.state(True, True)
        self.assertEqual(state['battery']['voltage_v'], 16)
        self.assertEqual(state['battery']['current_a'], 12)
        self.assertEqual(state['battery']['power_w'], 192)
        self.assertEqual(state['battery']['discharged_mah'], 123)
        self.assertEqual(state['throttle_percent'], 40)
        self.message('BATTERY_STATUS', id=0, voltages=[65535]*10, current_battery=-1,
                     current_consumed=-1, battery_remaining=-1)
        self.assertFalse(self.c.power.state(True, True)['battery']['available'])

    def test_estimator_reset_invalidates_origin_and_stops_old_setpoints(self):
        self.healthy()
        self.c.home, self.c.target = [2, 3, -1], [2, 3, -3, .5]
        self.c.telemetry.armed, self.c.streaming = True, True
        self.message('ODOMETRY', reset_counter=1)
        self.assertIsNone(self.c.home)
        self.assertFalse(self.c.streaming)
        self.assertEqual(self.c.emergency.stage, 'landing')
        self.assertEqual(self.wire.calls[-1][1][2], 21)

    def test_unknown_landed_state_never_fabricates_landed(self):
        self.message('EXTENDED_SYS_STATE', landed_state=0)
        self.assertLess(self.c.telemetry.land_at, 0)

    def test_reset_before_arming_cancels_pending_takeoff_without_command(self):
        self.healthy()
        self.c.claim('operator')
        self.c.command('operator', {'action': 'takeoff', 'height': 2})
        self.message('ODOMETRY', reset_counter=1)
        self.c.tick()
        self.assertEqual(self.c.operation, 'error')
        self.assertFalse(self.c.streaming)
        self.assertIsNone(self.c.target)
        self.assertEqual(self.wire.calls, [])

    def test_controller_handshake_streams_then_mode_then_arm(self):
        self.healthy()
        self.c.claim('operator')
        self.c.command('operator', {'action': 'takeoff', 'height': 2})
        for _ in range(28):
            self.now += .05
            self.message('HEARTBEAT', autopilot=12, type=2, base_mode=0, custom_mode=3 << 16)
            self.healthy()
            self.c.tick()
        commands = [args for name, args in self.wire.calls if name == 'command_long_send']
        self.assertEqual([args[2] for args in commands], [176])
        self.assertGreater(self.link.setpoints_sent, 20)
        for _ in range(23):
            self.now += .05
            self.message('HEARTBEAT', autopilot=12, type=2, base_mode=0, custom_mode=6 << 16)
            self.healthy()
            self.c.tick()
        commands = [args for name, args in self.wire.calls if name == 'command_long_send']
        self.assertEqual([args[2] for args in commands], [176, 400])


if __name__ == '__main__':
    unittest.main()
