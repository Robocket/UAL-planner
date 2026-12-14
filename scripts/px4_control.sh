#!/usr/bin/env bash
# Thin ROS launch entry; implementation and environment setup belong to src.
set -eo pipefail
ROOT=$(cd -P "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source "${ROS_JAZZY_SETUP:-/opt/ros/jazzy/setup.bash}"
export UAL_WORKSPACE_ROOT="$ROOT"
export PYTHONPATH="$ROOT/src/PX4_Control:${PYTHONPATH:-}"
export UAL_LAUNCH_ARGV="$(python3 -c 'import json, sys; print(json.dumps(sys.argv[1:]))' "$@")"
exec ros2 launch "$ROOT/src/PX4_Control/launch/px4_control.launch.py"
