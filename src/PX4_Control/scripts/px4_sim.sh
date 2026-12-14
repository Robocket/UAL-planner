#!/usr/bin/env bash
set -eo pipefail
ROOT=${UAL_WORKSPACE_ROOT:-$(cd -P "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/../../.." && pwd)}
cd "$ROOT"
if [[ ! -x sim/venv/bin/python || ! -f sim/ros_ws/install/setup.bash ]]; then
  echo '请先运行 ./src/PX4_Control/tools/setup_px4_sim.sh' >&2
  exit 1
fi
# Use only this simulator's ROS overlay, even when launched from a project terminal.
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
# VS Code's Snap environment otherwise loads core20 GTK libraries into Gazebo.
unset GTK_PATH GTK_EXE_PREFIX GIO_MODULE_DIR GDK_PIXBUF_MODULE_FILE GDK_PIXBUF_MODULEDIR
unset GTK_IM_MODULE_FILE GSETTINGS_SCHEMA_DIR QT_QPA_PLATFORM_PLUGIN_PATH
if [[ -n ${XDG_DATA_DIRS_VSCODE_SNAP_ORIG:-} ]]; then
  export XDG_DATA_DIRS="$XDG_DATA_DIRS_VSCODE_SNAP_ORIG"
fi
source /opt/ros/jazzy/setup.bash
source "$ROOT/sim/ros_ws/install/setup.bash"
export PYTHONPATH="$ROOT/src/PX4_Control:${PYTHONPATH:-}"
export LD_LIBRARY_PATH="$ROOT/sim/install/agent/lib:${LD_LIBRARY_PATH:-}"
export PATH="$ROOT/sim/venv/bin:$PATH"
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID=83 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export UAL_PX4_DOMAIN_ID=83 UAL_CONTROL_DOMAIN_ID=84
export UAL_NAMESPACE="${UAL_NAMESPACE-ual_sim}"
export UAL_PX4_TRANSPORT=dds
export UAL_CONTROL_DISCOVERY_RANGE="${UAL_CONTROL_DISCOVERY_RANGE:-LOCALHOST}"
export PX4_UXRCE_DDS_NS="$UAL_NAMESPACE" PX4_UXRCE_DDS_PORT=8889
export GZ_PARTITION=ual_px4_sim GZ_IP=127.0.0.1 GZ_DISTRO=harmonic
exec "$ROOT/sim/venv/bin/python" -m px4_web_control.px4_sim "$@"
