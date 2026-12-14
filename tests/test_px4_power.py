"""Telemetry validity must not invent throttle or electrical consumption."""
import json
import math
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/ 'src' / 'PX4_Control'))
from px4_web_control.power import PowerTelemetry


class PowerTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.0
        self.power = PowerTelemetry(lambda: self.now)

    def battery(self, **overrides):
        fields = dict(connected=True, id=1, priority=0, voltage_v=15.6,
                      current_a=10., discharged_mah=120., remaining=.75, warning=0)
        self.power.battery(SimpleNamespace(**(fields | overrides)))

    def state(self, connected=True, armed=True):
        return self.power.state(connected, armed)

    def test_thrust_is_negative_body_z_and_disarm_is_zero(self):
        self.power.thrust([0., 0., -.63])
        self.assertEqual(self.state()['throttle_percent'], 63.)
        self.assertEqual(self.state(armed=False)['throttle_percent'], 0.)
        self.assertIsNone(self.state(connected=False, armed=False)['throttle_percent'])

    def test_valid_electrical_readings_and_power_units(self):
        self.battery()
        b = self.state()['battery']
        self.assertTrue(b['available'])
        self.assertEqual(b['remaining_percent'], 75.)
        self.assertEqual(b['power_w'], 156.)
        self.assertEqual(b['discharged_mah'], 120.)

    def test_simulator_without_current_sensor_does_not_claim_zero_consumption(self):
        self.battery(current_a=-1., discharged_mah=0.)
        b = self.state()['battery']
        self.assertEqual(b['remaining_percent'], 75.)
        for field in ['current_a', 'power_w', 'discharged_mah']:
            self.assertIsNone(b[field])

    def test_real_zero_readings_and_independent_discharge_counter_remain_valid(self):
        self.battery(current_a=0., discharged_mah=0., remaining=0.)
        b = self.state()['battery']
        self.assertEqual(b['remaining_percent'], 0.)
        self.assertEqual(b['power_w'], 0.)
        self.assertEqual(b['discharged_mah'], 0.)
        self.battery(current_a=-1., discharged_mah=45.)
        self.assertEqual(self.state()['battery']['discharged_mah'], 45.)

    def test_invalid_or_nan_fields_never_break_state_json(self):
        self.battery(voltage_v=0., current_a=math.nan, remaining=-1., discharged_mah=-1.)
        self.power.thrust([0., 0., math.nan])
        s = self.state()
        json.dumps(s, allow_nan=False)
        self.assertIsNone(s['throttle_percent'])
        for name in ['voltage_v', 'current_a', 'remaining_percent', 'discharged_mah', 'power_w']:
            self.assertIsNone(s['battery'][name])
        for thrust in [math.inf, -1.1, .4]:
            self.power.thrust([0., 0., thrust])
            self.assertIsNone(self.state()['throttle_percent'])

    def test_thrust_and_battery_expire_independently(self):
        self.battery()
        self.power.thrust([0., 0., -.5])
        self.now += 1.1
        self.assertIsNone(self.state()['throttle_percent'])
        self.assertTrue(self.state()['battery']['available'])
        self.now += 2
        self.assertFalse(self.state()['battery']['available'])
        self.assertIsNone(self.state()['battery']['remaining_percent'])

    def test_multiple_batteries_choose_one_fresh_primary_without_mixing_fields(self):
        self.battery()
        self.now += 2
        self.battery(id=2, priority=1, voltage_v=12., current_a=2., discharged_mah=15.)
        self.assertEqual(self.state()['battery']['id'], 1)
        self.now += 1.1
        b = self.state()['battery']
        self.assertEqual(b['id'], 2)
        self.assertEqual(b['power_w'], 24.)
        self.assertEqual(b['discharged_mah'], 15.)
        self.battery(id=2, priority=1, connected=False)
        self.assertFalse(self.state()['battery']['available'])

    def test_link_loss_hides_all_power_values(self):
        self.battery()
        self.power.thrust([0., 0., -.5])
        s = self.state(connected=False)
        self.assertIsNone(s['throttle_percent'])
        self.assertFalse(s['battery']['available'])
        self.assertIsNone(s['battery']['voltage_v'])


if __name__ == '__main__':
    unittest.main()
