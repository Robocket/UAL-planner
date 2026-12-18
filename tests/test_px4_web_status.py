"""A live aircraft executor must not be reported offline without GPS/VINS."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'PX4_Control'))
from px4_web_control.px4_web import aircraft_connected, connection_summary


class WebConnectionStatus(unittest.TestCase):
    def test_live_mavlink_without_position_still_connected(self):
        state = {'aircraft_connected': True, 'connected': False,
                 'bridge': {'transport': 'mavlink', 'link_connected': True}}
        self.assertTrue(aircraft_connected(state))
        self.assertIn('PX4 USB：已连接', connection_summary(state))
        self.assertIn('定位：未就绪', connection_summary(state))

    def test_live_executor_with_usb_unplugged_is_distinct(self):
        state = {'aircraft_connected': True, 'connected': False,
                 'bridge': {'transport': 'mavlink', 'link_connected': False}}
        self.assertTrue(aircraft_connected(state))
        self.assertIn('PX4 USB：未连接', connection_summary(state))

    def test_stale_executor_overrides_old_valid_position(self):
        state = {'aircraft_connected': False, 'connected': True}
        self.assertFalse(aircraft_connected(state))
        self.assertEqual(connection_summary(state), '未连接')

    def test_legacy_position_gateway_and_startup_remain_compatible(self):
        self.assertTrue(aircraft_connected({'connected': True}))
        self.assertFalse(aircraft_connected({}))


if __name__ == '__main__':
    unittest.main()
