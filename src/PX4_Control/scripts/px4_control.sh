#!/usr/bin/env bash
# Run one component on the ground PC or onboard companion computer.
set -eo pipefail
ROOT=${UAL_WORKSPACE_ROOT:-$(cd -P "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../../.." && pwd)}
cd "$ROOT"
ROLE=${1:-}
case "$ROLE" in
  ground) MODULE=px4_web_control ;;
  onboard) MODULE=px4_web_control.onboard ;;
  watchdog) MODULE=px4_web_control.watchdog_node ;;
  *) echo '用法：./scripts/px4_control.sh ground|onboard|watchdog' >&2; exit 2 ;;
esac
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_LOCALHOST_ONLY
source /opt/ros/jazzy/setup.bash
# The ground gateway needs only standard ROS messages, not PX4 or Gazebo.
if [[ "$ROLE" == onboard && -f sim/ros_ws/install/setup.bash ]]; then
  source "$ROOT/sim/ros_ws/install/setup.bash"
fi
export PYTHONPATH="$ROOT/src/PX4_Control:${PYTHONPATH:-}"
export UAL_PX4_DOMAIN_ID="${UAL_PX4_DOMAIN_ID:-83}"
export UAL_CONTROL_DOMAIN_ID="${UAL_CONTROL_DOMAIN_ID:-84}"
export UAL_CONTROL_DISCOVERY_RANGE="${UAL_CONTROL_DISCOVERY_RANGE:-SUBNET}"
export UAL_NAMESPACE="${UAL_NAMESPACE-ual_sim}"
if [[ "$UAL_PX4_DOMAIN_ID" == "$UAL_CONTROL_DOMAIN_ID" ]]; then
  echo '机载 PX4 域与 Wi-Fi 控制域必须不同。' >&2; exit 2
fi
PYTHON_BIN=${UAL_PYTHON:-$ROOT/sim/venv/bin/python}
if [[ ! -x "$PYTHON_BIN" ]]; then PYTHON_BIN=python3; fi
exec "$PYTHON_BIN" -m "$MODULE"
