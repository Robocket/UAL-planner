#!/usr/bin/env bash
# Run the real-aircraft control chain on the companion computer.
set -eo pipefail
ROOT=${UAL_WORKSPACE_ROOT:-$(cd -P "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../../.." && pwd)}
cd "$ROOT"
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo '需要 ROS 2 Jazzy：先运行 ./src/PX4_Control/tools/setup_px4_flight.sh。' >&2
  exit 1
fi
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_LOCALHOST_ONLY
source /opt/ros/jazzy/setup.bash
if [[ -f sim/ros_ws/install/setup.bash ]]; then
  source "$ROOT/sim/ros_ws/install/setup.bash"
fi
export LD_LIBRARY_PATH="$ROOT/sim/install/agent/lib:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="$ROOT/src/PX4_Control:${PYTHONPATH:-}"
export UAL_PX4_DOMAIN_ID="${UAL_PX4_DOMAIN_ID:-83}"
export UAL_CONTROL_DOMAIN_ID="${UAL_CONTROL_DOMAIN_ID:-84}"
export UAL_CONTROL_DISCOVERY_RANGE="${UAL_CONTROL_DISCOVERY_RANGE:-SUBNET}"
export UAL_NAMESPACE="${UAL_NAMESPACE-ual_sim}"
if [[ "$UAL_PX4_DOMAIN_ID" == "$UAL_CONTROL_DOMAIN_ID" ]]; then
  echo '机载 PX4 域与 Wi-Fi 控制域必须不同。' >&2; exit 2
fi
# The DDS Agent and onboard private side stay on the aircraft loopback.
export ROS_DOMAIN_ID="$UAL_PX4_DOMAIN_ID"
export XRCE_DOMAIN_ID_OVERRIDE="$UAL_PX4_DOMAIN_ID"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
PYTHON_BIN=${UAL_PYTHON:-$ROOT/sim/venv/bin/python}
if [[ ! -x "$PYTHON_BIN" ]]; then PYTHON_BIN=python3; fi
export UAL_PYTHON="$PYTHON_BIN"
exec "$PYTHON_BIN" -m px4_web_control.px4_flight "$@"
