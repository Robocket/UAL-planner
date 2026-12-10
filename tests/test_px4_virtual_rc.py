"""Virtual RC policy without a flight controller or ROS process."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'apps'))
from px4_web_control.control import Controller
from px4_web_control.virtual_rc import VirtualRC, RC_PARAMETERS
from px4_web_control.mavlink_parameters import encode, decode
from px4_web_control.link_watchdog import LinkWatchdog
from px4_web_control.mavlink_transport import MAVLinkTransport


class VirtualRCTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.commands, self.outputs = [], []
        self.c = Controller(lambda *args: self.commands.append(args),
                            lambda _: self.fail('Virtual RC must not publish position setpoints'), lambda: self.now)
        self.link = SimpleNamespace(read_only=False, linked=lambda:True, parameters=dict(RC_PARAMETERS),
                                    attitude_at=self.now, estimator_at=self.now, estimator_flags=1 | 32 | 128)
        self.rc = VirtualRC(self.c, lambda: self.link, lambda axes:self.outputs.append(list(axes)))
        self.t = self.c.telemetry
        self.t.nav = 1
        self.t.preflight = True
        self.t.landed = True
        self.fresh()
        self.c.claim('operator')

    def fresh(self):
        self.t.status_at = self.t.land_at = self.now
        self.link.attitude_at = self.link.estimator_at = self.now

    def action(self, action, **fields):
        self.rc.command('operator', {'action':action, **fields})

    def enable(self):
        self.action('rc_enable')
        for _ in range(21):
            self.now += .05
            self.fresh()
            self.c.heartbeat('operator')
            self.rc.tick()

    def airborne(self):
        self.enable()
        self.t.armed, self.t.landed = True, False
        self.rc.tick()

    def test_no_horizontal_position_needed_but_attitude_and_altitude_required(self):
        self.assertFalse(self.t.valid)
        self.assertTrue(self.rc.healthy())
        self.link.estimator_flags = 1
        self.assertFalse(self.rc.healthy())
        with self.assertRaises(ValueError): self.action('rc_enable')

    def test_enable_only_switches_mode_and_keeps_low_throttle(self):
        self.enable()
        self.assertEqual(self.commands, [(176, 1., 2.)])
        self.assertTrue(all(axes == [0,0,-1,0] for axes in self.outputs))
        self.assertFalse(self.t.armed)
        self.assertTrue(self.rc.state()['arm_ready'])

    def test_read_only_bad_parameters_and_wrong_owner_block_enable(self):
        self.link.read_only = True
        with self.assertRaises(ValueError): self.action('rc_enable')
        self.link.read_only = False
        self.link.parameters['NAV_RCL_ACT'] = 2
        with self.assertRaises(ValueError): self.action('rc_enable')
        with self.assertRaises(ValueError): self.rc.command('other',{'action':'rc_enable'})
        self.assertEqual(self.commands, [])

    def test_arm_requires_stream_health_preflight_and_land_state(self):
        self.action('rc_enable')
        with self.assertRaises(ValueError): self.action('rc_arm')
        self.rc.sent = 20
        self.t.preflight = False
        with self.assertRaises(ValueError): self.action('rc_arm')
        self.t.preflight = True
        self.action('rc_arm')
        self.assertEqual(self.commands[-1], (400,1.))
        self.assertFalse(self.t.armed)  # never infer ACK/arming from a sent request
        self.t.armed = True
        self.rc.tick()
        self.assertEqual(self.outputs[-1], [0,0,-1,0])

    def test_explicit_up_input_starts_lift_and_release_returns_center(self):
        self.enable()
        self.t.armed = True
        self.action('rc_input', forward=0,right=0,up=1,yaw=0)
        self.rc.tick()
        self.assertEqual(self.outputs[-1], [0,0,.5,0])
        self.now += .4; self.fresh(); self.rc.tick()
        self.assertEqual(self.outputs[-1], [0,0,0,0])
        self.assertFalse(self.rc.landing)  # browser input timeout is not gateway loss

    def test_airborne_two_axes_are_bounded_and_disconnect_centers(self):
        self.airborne()
        self.action('rc_input', forward=1,right=-1,up=1,yaw=-1)
        self.rc.tick()
        self.assertEqual(self.outputs[-1], [.35,-.35,.5,-.4])
        self.c.disconnect('operator')
        self.rc.tick()
        self.assertEqual(self.outputs[-1], [0,0,0,0])
        self.assertFalse(self.rc.landing)

    def test_invalid_axes_and_midair_disarm_disable_are_rejected(self):
        self.airborne()
        for value in (math.nan, math.inf, True, '1', 1.1):
            with self.assertRaises(ValueError): self.action('rc_input',forward=value,right=0,up=0,yaw=0)
        for action in ('rc_disable','rc_disarm'):
            with self.assertRaises(ValueError): self.action(action)
        self.assertFalse(any(cmd[:2] == (400,0) for cmd in self.commands))

    def test_land_uses_existing_action_and_cannot_resume_sticks(self):
        self.airborne()
        self.action('rc_land')
        self.assertEqual(self.commands[-1], (21,))
        self.assertTrue(self.rc.landing)
        with self.assertRaises(ValueError): self.action('rc_input',forward=1,right=0,up=0,yaw=0)

    def test_disarmed_emergency_does_not_issue_land_command(self):
        self.enable()
        count = len(self.commands)
        self.rc.land('test emergency', emergency=True)
        self.assertEqual(len(self.commands), count)
        self.assertFalse(self.rc.landing)

    def test_mode_rejection_times_out_without_arm(self):
        self.action('rc_enable')
        self.t.nav = 0
        self.now += 6; self.fresh(); self.rc.tick()
        self.assertFalse(self.rc.active)
        self.assertFalse(any(cmd[0] == 400 for cmd in self.commands))

    def test_missing_usb_or_telemetry_stops_sticks_and_requests_land(self):
        self.airborne()
        before = len(self.outputs)
        self.now += 2
        self.rc.tick()
        self.assertTrue(self.rc.landing)
        self.assertEqual(len(self.outputs), before)
        self.assertEqual(self.commands[-1], (21,))

    def test_watchdog_without_position_requests_land_not_return_home(self):
        events=[]
        watch=LinkWatchdog(events.append, clock=lambda:self.now)
        watch.update({'connected':False,'armed':True,'operation':'rc_flying','link_age':3,
                      'emergency':{'active':False},'bridge':{'link_connected':True},'virtual_rc':{'active':True}})
        watch.tick()
        self.assertEqual(events[0]['action'],'land')
        self.assertEqual(self.commands, [])  # detector does not operate flight transport

    def test_parameter_encoding_preserves_int32_bits_and_float_values(self):
        for n in (0,1,3,-1,2147483647): self.assertEqual(decode(encode(n,6),6),n)
        self.assertEqual(decode(encode(.5,9),9),.5)

    def test_manual_wire_axis_mapping_center_and_low_throttle(self):
        calls=[]
        wire=SimpleNamespace(manual_control_send=lambda *args:calls.append(args))
        transport=MAVLinkTransport(self.c,SimpleNamespace(mav=wire))
        transport.target=(1,1);transport.heartbeat_at=self.now
        transport.manual_control([.35,-.35,0,.4])
        self.assertEqual(calls[-1],(1,350,-350,500,400,0))
        transport.manual_control([0,0,-1,0])
        self.assertEqual(calls[-1][3],0)
        transport.read_only=True
        transport.manual_control([1,1,1,1])
        self.assertEqual(len(calls),2)


if __name__ == '__main__': unittest.main()
