"""The simulator and web console keep independent lifecycles in one registry."""
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'PX4_Control'))
from px4_web_control import px4_runtime


class ServiceSplit(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.path = Path(self.tmp.name) / "processes.json"
        px4_runtime.save([
            {"name": "onboard", "pid": 999001, "start": None, "service": "sim"},
            {"name": "web", "pid": 999002, "start": None, "service": "web"},
            {"name": "web_lan", "pid": 999003, "start": None, "service": "web"},
            {"name": "agent", "pid": 999004, "start": None, "service": "flight"},
            {"name": "flight-onboard", "pid": 999005, "start": None, "service": "flight"},
        ], self.path)

    def tearDown(self):
        self.tmp.cleanup()

    def test_missing_registry_is_empty(self):
        self.assertEqual(px4_runtime.records(self.path.parent / "absent.json"), [])

    def test_legacy_records_get_a_service(self):
        self.assertEqual(px4_runtime.service_of({"name": "web"}), "web")
        self.assertEqual(px4_runtime.service_of({"name": "web_lan"}), "web")
        self.assertEqual(px4_runtime.service_of({"name": "px4"}), "sim")
        self.assertEqual(px4_runtime.service_of({"name": "agent", "service": "flight"}), "flight")

    def test_stopping_web_keeps_simulation_and_flight_records(self):
        px4_runtime.stop_service("web", self.path)
        remaining = px4_runtime.records(self.path)
        self.assertEqual([record["name"] for record in remaining],
                         ["onboard", "agent", "flight-onboard"])

    def test_stopping_sim_keeps_web_and_flight_records(self):
        px4_runtime.stop_service("sim", self.path)
        remaining = px4_runtime.records(self.path)
        self.assertEqual([record["name"] for record in remaining],
                         ["web", "web_lan", "agent", "flight-onboard"])

    def test_stopping_flight_keeps_simulation_and_web_records(self):
        px4_runtime.stop_service("flight", self.path)
        remaining = px4_runtime.records(self.path)
        self.assertEqual([record["name"] for record in remaining],
                         ["onboard", "web", "web_lan"])

    def test_wildcard_host_uses_loopback_url(self):
        self.assertEqual(px4_runtime.browse_url("0.0.0.0", 8765), "http://127.0.0.1:8765")
        self.assertEqual(px4_runtime.browse_url("192.168.1.20", 8765), "http://192.168.1.20:8765")


if __name__ == '__main__':
    unittest.main()
