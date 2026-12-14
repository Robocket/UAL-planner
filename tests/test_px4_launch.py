"""Exercise source launch entrypoints without opening a flight-control link."""
import os
from pathlib import Path
import subprocess
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]
JAZZY = Path('/opt/ros/jazzy/setup.bash')


@unittest.skipUnless(sys.platform == 'linux' and JAZZY.is_file(), 'Requires ROS 2 Jazzy')
class LaunchEntrypoints(unittest.TestCase):
    def run_entrypoint(self, component, *arguments):
        env = dict(os.environ)
        env.pop('UAL_LAUNCH_ARGV', None)
        return subprocess.run(
            ['bash', str(ROOT / f'scripts/px4_{component}.sh'), *arguments],
            cwd='/tmp', env=env, text=True, stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT, timeout=20,
        )

    def test_existing_help_arguments_work_from_outside_checkout(self):
        for component in ['flight', 'sim', 'web']:
            with self.subTest(component=component):
                result = self.run_entrypoint(component, '--help')
                self.assertEqual(result.returncode, 0, result.stdout)
                self.assertIn('usage:', result.stdout)

    def test_argument_errors_reach_the_calling_shell(self):
        for component in ['flight', 'sim', 'web']:
            with self.subTest(component=component):
                result = self.run_entrypoint(component, 'status', '--unknown-option')
                self.assertNotEqual(result.returncode, 0, result.stdout)
                self.assertIn('unrecognized arguments', result.stdout)

    def test_status_entrypoints_do_not_require_a_connected_controller(self):
        for component in ['flight', 'sim', 'web']:
            with self.subTest(component=component):
                result = self.run_entrypoint(component, 'status')
                self.assertEqual(result.returncode, 0, result.stdout)
                self.assertIn('sim/logs', result.stdout)

    def test_removed_transmitter_configuration_is_rejected(self):
        for arguments in [('configure-rc',), ('status', '--apply')]:
            with self.subTest(arguments=arguments):
                result = self.run_entrypoint('flight', *arguments)
                self.assertNotEqual(result.returncode, 0, result.stdout)
                self.assertIn('error:', result.stdout)


if __name__ == '__main__':
    unittest.main()
