#!/usr/bin/env bash
# Source setup and launch only; camera/recording implementation belongs to src.
set -eo pipefail
ROOT=$(cd -P "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source "${ROS_JAZZY_SETUP:-/opt/ros/jazzy/setup.bash}"
if [[ -f "$ROOT/install/jazzy/setup.bash" ]]; then source "$ROOT/install/jazzy/setup.bash"; fi
if [[ -n "${REALSENSE_SETUP:-}" ]]; then source "$REALSENSE_SETUP"; fi
export PYTHONPATH="$ROOT/src/Sensor_Recording:${PYTHONPATH:-}"
exec ros2 launch "$ROOT/src/Sensor_Recording/launch/realsense_record.launch.py" "$@"
