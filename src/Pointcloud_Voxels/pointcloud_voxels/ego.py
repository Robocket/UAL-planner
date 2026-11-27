"""Single-snapshot EGO-Planner adapter; no odometry/FSM/controller is implied."""

from dataclasses import dataclass

import numpy as np

from .planning import planning_grid


@dataclass(frozen=True)
class EgoPlanResult:
    waypoints: np.ndarray
    velocities: np.ndarray
    accelerations: np.ndarray
    time_from_start: np.ndarray
    control_points: np.ndarray
    knot_interval: float
    length: float


def require_native():
    try:
        from . import _ego_native
    except ImportError as error:
        raise RuntimeError(
            'EGO native module is unavailable; run scripts/build_jazzy.sh and '
            'source install/jazzy/setup.bash (no automatic A* fallback)'
        ) from error
    return _ego_native


def plan_ego(start, target, obstacles, resolution=1.0, inflation=0.5,
             margin_xy=5.0, margin_z=3.0, start_clearance=0.5,
             goal_clearance=0.5, max_grid_cells=200000, *,
             max_velocity=2.0, max_acceleration=2.0,
             control_point_distance=1.0, clearance=0.5, sample_period=0.1):
    """Optimize a cubic B-spline with EGO's ESDF-free rebound objective.

    The observed target object's exclusion and endpoint clearing are demo
    policies inherited from the caller. Unknown/unobserved cells inside the
    snapshot are free. Map exterior is occupied. None means optimization or
    complete-curve collision validation failed; never returns an A* polyline.
    """
    for name, value in (('max_velocity', max_velocity),
                        ('max_acceleration', max_acceleration),
                        ('control_point_distance', control_point_distance),
                        ('clearance', clearance), ('sample_period', sample_period)):
        if not np.isfinite(value) or value <= 0:
            raise ValueError(f'{name} must be finite and positive')
    start, target, occupied, lower, resolution, _, _ = planning_grid(
        start, target, obstacles, resolution, inflation, margin_xy, margin_z,
        start_clearance, goal_clearance, max_grid_cells)
    native = require_native()
    result = native.optimize(
        occupied, lower, resolution, start, target, float(max_velocity),
        float(max_acceleration), float(control_point_distance), float(clearance),
        float(sample_period))
    if result is None:
        return None
    length = float(np.linalg.norm(np.diff(result['waypoints'], axis=0), axis=1).sum())
    return EgoPlanResult(**result, length=length)
