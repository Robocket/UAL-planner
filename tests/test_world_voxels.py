"""Fixed lattice, historical pose alignment and legacy NED/GPS regressions."""

from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'Pointcloud_Voxels'))
from pointcloud_voxels.core import voxelize
from pointcloud_voxels.odometry_adapter import OdometryAdapter
from pointcloud_voxels.planning import planning_grid
from pointcloud_voxels.world import (
    PoseUnavailable, WorldFrame, rotation, rotation_quaternion, transform_points,
)


class FixedWorldTests(unittest.TestCase):
    def test_planner_window_uses_the_same_origin_aligned_lattice(self):
        centers = []
        for start in [[.1, .1, .1], [.8, .8, .8]]:
            _, _, occupied, lower, size, _, _ = planning_grid(
                start, [7.7, 3.7, 2.7], [[3.2, 1.2, 1.2]],
                inflation=0, start_clearance=0, goal_clearance=0)
            np.testing.assert_allclose(lower/size, np.round(lower/size))
            centers.append(lower + (np.argwhere(occupied)+.5)*size)
        np.testing.assert_allclose(centers[0], [[3.5, 1.5, 1.5]])
        np.testing.assert_allclose(centers[0], centers[1])

    def test_static_object_keeps_cells_when_aircraft_translates_and_turns(self):
        world = WorldFrame(np.eye(4), origin=[10, 20, 30])
        scene = np.array([[3.13, 1.12, 0.24], [3.22, 1.17, 0.29], [3.65, 1.15, 0.27]])
        expected = voxelize(scene).indices
        for stamp, position, q in [(100, [10, 20, 30], [0, 0, 0, 1]),
                                   (101, [11, 21, 31], [0, 0, 2**-.5, 2**-.5])]:
            world.append(stamp*10**9, position, q)
            transform = world.at(stamp*10**9)
            sensor_points = (scene-transform[:3, 3]) @ transform[:3, :3]
            restored = transform_points(sensor_points, transform)
            np.testing.assert_allclose(restored, scene, atol=1e-12)
            np.testing.assert_array_equal(voxelize(restored).indices, expected)

    def test_acquisition_pose_is_interpolated_not_replaced_by_latest(self):
        world = WorldFrame(np.eye(4), origin=[0, 0, 0], max_gap=2)
        world.append(100*10**9, [0, 0, 0], [0, 0, 0, 1])
        world.append(102*10**9, [2, 4, 6], [0, 0, 1, 0])
        world.append(120*10**9, [99, 99, 99], [0, 0, 0, 1])
        np.testing.assert_allclose(transform_points([[1, 0, 0]], world.at(101*10**9)),
                                   [[1, 3, 3]], atol=1e-12)

    def test_extrinsic_translation_rotates_with_body_and_origin_stays_fixed(self):
        extrinsic = np.eye(4)
        extrinsic[:3, 3] = [1, 0, 0]
        world = WorldFrame(extrinsic)
        world.append(100*10**9, [10, 20, 30], [0, 0, 0, 1])
        world.append(101*10**9, [10, 20, 30], [0, 0, 2**-.5, 2**-.5])
        np.testing.assert_allclose(world.at(101*10**9)[:3, 3], [0, 1, 0], atol=1e-12)
        world.append(1*10**9, [50, 60, 70], [0, 0, 0, 1])
        np.testing.assert_array_equal(world.origin, [10, 20, 30])
        self.assertEqual(world.times, [10**9])

    def test_missing_stale_and_large_gap_poses_are_rejected(self):
        world = WorldFrame(np.eye(4), origin=[0, 0, 0])
        with self.assertRaises(PoseUnavailable):
            world.at(100*10**9)
        world.append(100*10**9, [0, 0, 0], [0, 0, 0, 1])
        for stamp in [99*10**9, 101*10**9]:
            with self.assertRaises(PoseUnavailable):
                world.at(stamp)
        world.append(102*10**9, [1, 0, 0], [0, 0, 0, 1])
        with self.assertRaises(PoseUnavailable):
            world.at(101*10**9)

    def test_invalid_odometry_does_not_establish_origin(self):
        world = WorldFrame(np.eye(4))
        for p, q in [([0, 0, 0], [0, 0, 0, 0]), ([np.nan, 0, 0], [0, 0, 0, 1])]:
            with self.assertRaises(ValueError):
                world.append(100*10**9, p, q)
        self.assertIsNone(world.origin)

    def test_opposite_quaternion_sign_and_near_pi_rotation(self):
        world = WorldFrame(np.eye(4), max_gap=2)
        world.append(100*10**9, [0, 0, 0], [0, 0, 1, 0])
        world.append(102*10**9, [0, 0, 0], [0, 0, -1, 0])
        matrix = world.at(101*10**9)[:3, :3]
        np.testing.assert_allclose(matrix, np.diag([-1, -1, 1]), atol=1e-12)
        np.testing.assert_allclose(rotation(rotation_quaternion(matrix)), matrix, atol=1e-12)

    def test_bounded_buffer_and_out_of_order_pose(self):
        world = WorldFrame(np.eye(4), capacity=3, max_gap=2)
        for stamp in [100, 102, 101, 103]:
            world.append(stamp*10**9, [stamp, 0, 0], [0, 0, 0, 1])
        self.assertEqual(world.times, [101*10**9, 102*10**9, 103*10**9])
        with self.assertRaises(PoseUnavailable):
            world.at(100*10**9)


class PoseAdapterTests(unittest.TestCase):
    def test_vins_metric_coordinates_need_no_gps(self):
        adapter = OdometryAdapter()
        p, q = adapter.convert([1, 2, 3], [0, 0, 0, 1])
        np.testing.assert_array_equal(p, [1, 2, 3])
        np.testing.assert_allclose(rotation(q), np.eye(3), atol=1e-12)
        self.assertIsNone(adapter.reference)

    def test_ned_translation_attitude_and_down_facing_mount(self):
        p, q = OdometryAdapter(orientation_frame='ned').convert([2, 3, -4], [0, 0, 0, 1])
        np.testing.assert_allclose(p, [3, 2, 4])
        # Body FRD +X north, +Y east, +Z down -> world ENU.
        np.testing.assert_allclose(rotation(q) @ [1, 0, 0], [0, 1, 0], atol=1e-12)
        np.testing.assert_allclose(rotation(q) @ [0, 0, 1], [0, 0, -1], atol=1e-12)

    def test_geodetic_enu_matches_geographiclib_documented_example(self):
        # https://geographiclib.sourceforge.io/html/CartConvert.1.html
        adapter = OdometryAdapter('geodetic', reference=[44, 33, 20])
        p, _ = adapter.convert([44.4, 33.3, 6000], [0, 0, 0, 1])
        np.testing.assert_allclose(p, [37288.97, 33374.29, 5783.64], atol=0.01)

    def test_geodetic_reference_does_not_follow_each_fix(self):
        adapter = OdometryAdapter('geodetic')
        first, _ = adapter.convert([121, 31, 3], [0, 0, 0, 1])
        second, _ = adapter.convert([121.001, 31, 13], [0, 0, 0, 1])
        np.testing.assert_allclose(first, [0, 0, 0], atol=1e-8)
        self.assertGreater(second[0], 90)
        self.assertAlmostEqual(second[2], 10, delta=.01)
        np.testing.assert_array_equal(adapter.reference, [121, 31, 3])


if __name__ == '__main__':
    unittest.main()
