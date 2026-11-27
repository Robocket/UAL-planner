"""Exercise the real compiled EGO optimizer, not a mocked/smoothed A* path."""

import unittest

import numpy as np

from pointcloud_voxels.ego import plan_ego
from pointcloud_voxels.planning import planning_grid


class EgoPlanningTests(unittest.TestCase):
    def test_exact_endpoints_derivatives_and_dynamic_limits(self):
        result = plan_ego([0, 0, 0], [10, 2, 1], [],
                          max_velocity=1.2, max_acceleration=0.8)
        self.assertIsNotNone(result)
        self.assertGreater(len(result.waypoints), 10)
        np.testing.assert_allclose(result.waypoints[[0, -1]], [[0, 0, 0], [10, 2, 1]], atol=1e-8)
        np.testing.assert_allclose(result.velocities[[0, -1]], 0, atol=1e-8)
        np.testing.assert_allclose(result.accelerations[[0, -1]], 0, atol=1e-8)
        self.assertTrue(np.all(np.diff(result.time_from_start) > 0))
        self.assertLessEqual(np.linalg.norm(result.velocities, axis=1).max(), 1.2)
        self.assertLessEqual(np.linalg.norm(result.accelerations, axis=1).max(), 0.8)

    def test_rebound_detours_around_wall_including_final_third(self):
        for x in (5.0, 8.0):
            with self.subTest(wall_x=x):
                wall = [[x, y, z] for y in np.arange(-1, 1.01, 0.25)
                        for z in np.arange(-1, 1.01, 0.25)]
                kwargs = dict(resolution=0.5, inflation=0.25, margin_xy=3.0,
                              margin_z=3.0, control_point_distance=0.5)
                result = plan_ego([0, 0, 0], [10, 0, 0], wall, **kwargs)
                self.assertIsNotNone(result)
                self.assertGreater(result.length, 10.1)
                _, _, grid, lower, res, _, _ = planning_grid(
                    [0, 0, 0], [10, 0, 0], wall, resolution=0.5,
                    inflation=0.25, margin_xy=3.0, margin_z=3.0)
                indices = np.floor((result.waypoints-lower)/res).astype(int)
                self.assertFalse(grid[tuple(indices.T)].any())

    def test_blocked_wall_returns_none(self):
        wall = [[5, y, z] for y in np.arange(-4, 4.01, 0.25)
                for z in np.arange(-4, 4.01, 0.25)]
        self.assertIsNone(plan_ego([0, 0, 0], [10, 0, 0], wall,
                                  resolution=0.5, inflation=0.5,
                                  margin_xy=2.0, margin_z=2.0))

    def test_stationary_and_vertical_trajectories(self):
        for goal in ([0, 0, 0], [0, 0, 6], [0.01, 0.01, 0.01]):
            result = plan_ego([0, 0, 0], goal, [])
            self.assertIsNotNone(result)
            self.assertTrue(np.isfinite(result.waypoints).all())
            np.testing.assert_allclose(result.waypoints[-1], goal, atol=1e-8)

    def test_invalid_input_and_resource_limits(self):
        for kwargs in ({'max_velocity': 0}, {'max_acceleration': -1},
                       {'sample_period': np.nan}, {'clearance': 0},
                       {'control_point_distance': 0}, {'max_grid_cells': 1},
                       {'control_point_distance': 1e-6}, {'sample_period': 1e-10},
                       {'max_velocity': 1e-310}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                plan_ego([0, 0, 0], [10, 0, 0], [], **kwargs)


if __name__ == '__main__':
    unittest.main()
