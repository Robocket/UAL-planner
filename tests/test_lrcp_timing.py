import unittest
from unittest.mock import patch

from src.LRCP_VINS.timing import Timing, scaled_intrinsics, solver_threads


class TimingTest(unittest.TestCase):
    def test_solver_threads(self):
        self.assertEqual(solver_threads(2, None, 4), 2)
        self.assertEqual(solver_threads(1, '4', 4), 4)
        for value in (True, 1.5, '', '0', '-1', '5', 'two'):
            with self.subTest(value=value), self.assertRaises(ValueError):
                solver_threads(1, value, 4)

    def test_pixel_centres(self):
        params = dict(fx=740., fy=742., cx=640., cy=360.)
        self.assertEqual(scaled_intrinsics(params, 2),
                         dict(fx=370., fy=371., cx=319.75, cy=179.75))
        self.assertEqual(scaled_intrinsics(params, 1), params)
        with self.assertRaises(ValueError):
            scaled_intrinsics(params, 3)

    def test_sample_and_delivery_are_independent(self):
        timing = Timing(2)
        with patch('time.monotonic_ns', side_effect=[0, 110000000, 230000000]):
            timing.add(1000000000, 1000000000)
            self.assertEqual(timing.stats(), {})
            timing.add(1100000000, 1000000000)
            timing.add(1200000000, 1000000000)
        self.assertEqual(timing.stats(), dict(count=2, sample_hz=10., received_hz=8.33,
                                             p50_ms=20., p95_ms=29., max_ms=30., regressions=0))

    def test_duplicate(self):
        timing = Timing()
        timing.add(1, 0)
        timing.add(1, 0)
        self.assertIsNone(timing.stats()['sample_hz'])
        self.assertEqual(timing.stats()['regressions'], 1)
