# EGO-Planner core used by UAL Planner

Source: https://github.com/ZJU-FAST-Lab/ego-planner

Pinned revision: `bfda51284c8c1b476043255a8145ef925a3778a5`.
The five files under `include/bspline_opt/` and `src/` were extracted from
`src/planner/bspline_opt/` at that revision. Upstream's GPL-3.0 license is
preserved in `LICENSE`. The bundled L-BFGS solver is from upstream's `lbfgs.hpp`.

This is the single-agent EGO-Planner optimization core, adapted to a static
LiDAR snapshot. It is not the complete EGO ROS 1 node or EGO-Swarm ROS 2 FSM.
The upstream project points ROS 2 users wanting the complete stack to
https://github.com/ZJU-FAST-Lab/ego-planner-swarm/tree/ros2_version .

Local changes to the core:

- Replace ROS parameter reads with typed velocity/acceleration/clearance
  arguments, preserving upstream launch objective weights. Remove ROS time,
  unused gradient-descent include and per-iteration progress output.
- Inspect the complete trajectory instead of the nearest two thirds.
- Use snapshot resolution for guide search. Supply `GridMap` and `AStar`
  interfaces from `native/include/`: bounded occupancy and a grid-aligned,
  resource-bounded guide search with conservative diagonal traversal.
- Guard A* intersection indices and reject degenerate directions. Do not reuse
  an earlier intersection when the current control point has no intersection.
- Replace compiler-specific variable-length arrays with vectors; initialize
  the optimizer stop flag.

The surrounding adapter fixes both endpoints and their zero velocity and
acceleration, checks every optimized cubic span using recursive Bezier convex
hulls, and uniformly stretches time to satisfy Euclidean velocity/acceleration
control-hull bounds. It exposes sampled relative times and derivatives for
visualization/inspection. No flight commands or simulated odometry are emitted.
