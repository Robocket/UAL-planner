#!/usr/bin/env bash
# Launch entry only. Device/estimator settings live in config/vins/.
set -eo pipefail
ROOT=$(cd -P "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source "${ROS_JAZZY_SETUP:-/opt/ros/jazzy/setup.bash}"
if [[ -f "$ROOT/install/jazzy/setup.bash" ]]; then source "$ROOT/install/jazzy/setup.bash"; fi
if [[ -n "${VINS_SETUP:-}" ]]; then source "$VINS_SETUP"; fi
if [[ -n "${REALSENSE_SETUP:-}" ]]; then source "$REALSENSE_SETUP"; fi
export PYTHONPATH="$ROOT/src/VINS_Bringup:${PYTHONPATH:-}"
exec ros2 launch "$ROOT/src/VINS_Bringup/launch/vins.launch.py" "$@"
