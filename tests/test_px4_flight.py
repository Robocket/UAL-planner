"""USB MAVLink startup selects a stable device and starts one serial owner."""
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'PX4_Control'))
from px4_web_control import px4_flight


class FlightManagerTests(unittest.TestCase):
    def test_serial_discovery_keeps_by_id_and_deduplicates(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            device = root/'ttyACM0'
            device.touch()
            stable = root/'usb-PX4'
            stable.symlink_to(device)
            def glob(pattern):
                return [str(stable)] if 'by-id' in pattern else [str(device)]
            with patch.object(px4_flight.glob, 'glob', side_effect=glob):
                self.assertEqual(px4_flight.serial_candidates(), [str(stable)])

    def test_mavlink_starts_watchdog_and_executor_without_agent(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            device = root/'ttyACM0'
            device.touch()
            calls = []
            def launch(command, **kwargs):
                calls.append((command, kwargs['env']))
                return SimpleNamespace(pid=123)
            with patch.multiple(px4_flight, SIM=root, ROOT=root), \
                 patch.object(px4_flight, 'records', return_value=[]), \
                 patch.object(px4_flight, 'save'), \
                 patch.object(px4_flight, 'identity', return_value='1'), \
                 patch.object(px4_flight.subprocess, 'run', return_value=SimpleNamespace(returncode=1)), \
                 patch.object(px4_flight.subprocess, 'Popen', side_effect=launch), \
                 patch.dict(sys.modules, {'pymavlink': SimpleNamespace()}):
                processes, endpoint = px4_flight.launch(str(device), 921600, False, 'mavlink', True)
            self.assertEqual([r['name'] for r in processes], ['watchdog', 'onboard'])
            self.assertIn('MAVLINK', endpoint)
            for _, env in calls:
                self.assertEqual(env['UAL_PX4_TRANSPORT'], 'mavlink')
                self.assertEqual(env['UAL_MAVLINK_DEVICE'], str(device))
                self.assertEqual(env['UAL_MAVLINK_READ_ONLY'], '1')

    def test_busy_port_and_udp_mavlink_are_rejected(self):
        with tempfile.TemporaryDirectory() as temp:
            device = Path(temp)/'ttyACM0'
            device.touch()
            with patch.object(px4_flight.subprocess, 'run', return_value=SimpleNamespace(returncode=0, stdout='123')), \
                 patch.dict(sys.modules, {'pymavlink': SimpleNamespace()}):
                with self.assertRaisesRegex(RuntimeError, '已被占用'):
                    px4_flight.launch(str(device), 921600, False)
        with self.assertRaisesRegex(RuntimeError, '仅用于 DDS'):
            px4_flight.launch(None, 921600, True)


if __name__ == '__main__':
    unittest.main()
