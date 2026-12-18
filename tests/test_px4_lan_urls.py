"""LAN URL diagnostics tolerate iproute2's empty/stale interface entries."""
import io
import sys
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'PX4_Control'))
from px4_web_control import px4_runtime


class LanUrlTest(unittest.TestCase):
    def test_empty_interface_object_is_skipped(self):
        output = '[{},{"ifname":"lo","addr_info":[]}]'
        with patch.object(px4_runtime.subprocess, "check_output", return_value=output):
            buffer = io.StringIO()
            with redirect_stdout(buffer):
                px4_runtime.print_lan_urls(8765, "0.0.0.0")
        self.assertEqual(buffer.getvalue(), "")

    def test_physical_interface_is_printed(self):
        output = ('[{"ifname":"wlP1p1s0","addr_info":'
                  '[{"scope":"global","local":"192.168.1.109"}]}]')
        with patch.object(px4_runtime.subprocess, "check_output", return_value=output), \
                patch.object(px4_runtime.Path, "exists", return_value=True):
            buffer = io.StringIO()
            with redirect_stdout(buffer):
                px4_runtime.print_lan_urls(8765, "0.0.0.0")
        self.assertIn("http://192.168.1.109:8765", buffer.getvalue())


if __name__ == "__main__":
    unittest.main()
