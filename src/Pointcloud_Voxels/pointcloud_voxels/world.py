"""Timestamped rigid poses and a fixed, takeoff-relative metric voxel frame."""

from bisect import bisect_left

import numpy as np

from .core import validate_transform


class PoseUnavailable(ValueError):
    """No sufficiently close pose exists for this acquisition."""


def quaternion(value):
    q = np.asarray(value, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all():
        raise ValueError('orientation must contain finite xyzw quaternion values')
    norm = np.linalg.norm(q)
    if not 0.9 <= norm <= 1.1:
        raise ValueError('orientation must be a unit quaternion (not an unset zero pose)')
    return q / norm


def rotation(value):
    x, y, z, w = quaternion(value)
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])


def slerp(first, second, fraction):
    dot = float(first @ second)
    if dot < 0:
        second, dot = -second, -dot
    dot = np.clip(dot, -1.0, 1.0)
    if dot > 0.9995:
        return quaternion(first + fraction * (second-first))
    angle = np.arccos(dot)
    return (np.sin((1-fraction)*angle)*first + np.sin(fraction*angle)*second) / np.sin(angle)


def transform_points(points, transform):
    return np.asarray(points, dtype=float).reshape(-1, 3) @ transform[:3, :3].T + transform[:3, 3]


def rotation_quaternion(matrix):
    """Stable xyzw conversion, including rotations near 180 degrees."""
    r = np.asarray(matrix)
    k = np.array([
        [r[0, 0]-r[1, 1]-r[2, 2], r[0, 1]+r[1, 0], r[0, 2]+r[2, 0], r[2, 1]-r[1, 2]],
        [r[0, 1]+r[1, 0], r[1, 1]-r[0, 0]-r[2, 2], r[1, 2]+r[2, 1], r[0, 2]-r[2, 0]],
        [r[0, 2]+r[2, 0], r[1, 2]+r[2, 1], r[2, 2]-r[0, 0]-r[1, 1], r[1, 0]-r[0, 1]],
        [r[2, 1]-r[1, 2], r[0, 2]-r[2, 0], r[1, 0]-r[0, 1], np.trace(r)],
    ]) / 3.0
    _, vectors = np.linalg.eigh(k)
    return vectors[:, -1]


class WorldFrame:
    """Keep world axes fixed; subtract a single body position, never each frame.

    The input must already be metric odometry in one consistent convention.
    The fixed frame inherits its axes (normally gravity-aligned ENU). Full body
    orientation and the calibrated LiDAR-to-body extrinsic are applied to every
    point. Pose interpolation uses sensor timestamps, including delayed masks.
    """

    def __init__(self, lidar_to_body, origin=None, capacity=8192,
                 max_gap=0.2, tolerance=0.03, reset_threshold=30.0):
        self.extrinsic = validate_transform(lidar_to_body).copy()
        if capacity < 2 or not np.isfinite([max_gap, tolerance, reset_threshold]).all():
            raise ValueError('invalid pose buffer configuration')
        if max_gap <= 0 or tolerance < 0 or reset_threshold <= 0:
            raise ValueError('pose timing limits must be positive (tolerance may be zero)')
        self.capacity = int(capacity)
        self.max_gap_ns = int(max_gap * 1e9)
        self.tolerance_ns = int(tolerance * 1e9)
        self.reset_ns = int(reset_threshold * 1e9)
        self.origin = self.position(origin) if origin is not None else None
        self.times, self.poses = [], []

    @staticmethod
    def position(value):
        result = np.asarray(value, dtype=float)
        if result.shape != (3,) or not np.isfinite(result).all():
            raise ValueError('position/origin must contain three finite metres')
        return result.copy()

    def append(self, stamp, position, orientation):
        p, q = self.position(position), quaternion(orientation)
        if stamp <= 0:
            raise ValueError('pose requires a positive acquisition timestamp')
        reset = bool(self.times and stamp < self.times[-1] - self.reset_ns)
        if reset:
            # A bag loop clears temporal state, but NEVER changes the origin.
            self.times.clear()
            self.poses.clear()
        if self.origin is None:
            self.origin = p.copy()
        index = bisect_left(self.times, stamp)
        if index < len(self.times) and self.times[index] == stamp:
            self.poses[index] = (p, q)
        else:
            self.times.insert(index, stamp)
            self.poses.insert(index, (p, q))
        if len(self.times) > self.capacity:
            del self.times[0]
            del self.poses[0]
        return reset

    def at(self, stamp):
        if not self.times or self.origin is None:
            raise PoseUnavailable('waiting for odometry and a takeoff origin')
        index = bisect_left(self.times, stamp)
        if index < len(self.times) and self.times[index] == stamp:
            p, q = self.poses[index]
        elif 0 < index < len(self.times):
            before, after = self.times[index-1:index+1]
            if after-before > self.max_gap_ns:
                raise PoseUnavailable('odometry gap exceeds pose_max_gap; no interpolation')
            fraction = (stamp-before)/(after-before)
            p0, q0 = self.poses[index-1]
            p1, q1 = self.poses[index]
            p, q = p0 + fraction*(p1-p0), slerp(q0, q1, fraction)
        else:
            nearest = 0 if index == 0 else len(self.times)-1
            if abs(self.times[nearest]-stamp) > self.tolerance_ns:
                raise PoseUnavailable('no odometry at cloud acquisition time; latest pose is not substituted')
            p, q = self.poses[nearest]
        body = np.eye(4)
        body[:3, :3] = rotation(q)
        body[:3, 3] = p - self.origin
        return body @ self.extrinsic
