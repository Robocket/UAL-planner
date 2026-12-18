#!/usr/bin/env bash
# Start only the browser console. The Gazebo/PX4 simulation is separate.
set -eo pipefail
ROOT=${UAL_WORKSPACE_ROOT:-$(cd -P "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../../.." && pwd)}
cd "$ROOT"
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo '需要 ROS 2 Jazzy。' >&2
  exit 1
fi
export UAL_PX4_DOMAIN_ID="${UAL_PX4_DOMAIN_ID:-83}"
export UAL_CONTROL_DOMAIN_ID="${UAL_CONTROL_DOMAIN_ID:-84}"
export UAL_CONTROL_DISCOVERY_RANGE="${UAL_CONTROL_DISCOVERY_RANGE:-SUBNET}"
export UAL_NAMESPACE="${UAL_NAMESPACE-ual_sim}"
if [[ "$UAL_PX4_DOMAIN_ID" == "$UAL_CONTROL_DOMAIN_ID" ]]; then
  echo '机载 PX4 域与 Wi-Fi 控制域必须不同。' >&2; exit 2
fi
# This manager only uses the standard library. The child px4_control.sh picks
# the interpreter that serves aiohttp; keep it consistent for both.
PYTHON_BIN=${UAL_PYTHON:-$ROOT/sim/venv/bin/python}
if [[ ! -x "$PYTHON_BIN" ]]; then PYTHON_BIN=python3; fi
export UAL_PYTHON="$PYTHON_BIN"
export PYTHONPATH="$ROOT/src/PX4_Control:${PYTHONPATH:-}"
exec "$PYTHON_BIN" -m px4_web_control.px4_web "$@"
