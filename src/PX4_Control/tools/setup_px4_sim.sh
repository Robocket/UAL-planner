#!/usr/bin/env bash
# All downloaded sources, packages, builds and run-time data stay in ignored sim/.
set -eo pipefail
ROOT=$(cd -P "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
cd "$ROOT"
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo '需要 Ubuntu 24.04 / ROS 2 Jazzy。先安装 ROS 2 及 ros-jazzy-ros-gz。' >&2
  exit 1
fi
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/jazzy/setup.bash
for tool in git cmake g++ make gz colcon; do
  command -v "$tool" >/dev/null || { echo "缺少系统依赖：$tool" >&2; exit 1; }
done
python3 - <<'PY'
import em, jinja2, yaml, numpy, packaging, jsonschema, rclpy
if not hasattr(em, 'RAW_OPT'):
    raise SystemExit('PX4 v1.16 需要 empy 3.x（Ubuntu python3-empy），请勿安装 empy 4。')
PY
mkdir -p sim/sources sim/ros_ws/src sim/logs sim/runtime
touch sim/COLCON_IGNORE
python3 -m venv --without-pip --system-site-packages sim/venv
sim/venv/bin/python -m pip install -r src/PX4_Control/requirements_px4_sim.txt > sim/logs/python-install.log 2>&1
export PATH="$ROOT/sim/venv/bin:$PATH" GZ_DISTRO=harmonic
JOBS=${UAL_BUILD_JOBS:-2}

retry_network() {
  local attempt
  for attempt in 1 2 3; do
    if "$@"; then return 0; fi
    echo "网络下载失败（第 $attempt/3 次），保留已有缓存。" >&2
    if [[ $attempt != 3 ]]; then sleep 2; fi
  done
  return 1
}

clone_pinned() {
  local url=$1 ref=$2 commit=$3 path=$4
  if [[ ! -d "$path/.git" ]]; then
    retry_network git clone --depth 1 --branch "$ref" "$url" "$path"
  fi
  if [[ "$(git -C "$path" rev-parse HEAD)" != "$commit" ]]; then
    if [[ -n "$(git -C "$path" status --porcelain)" ]]; then
      echo "$path 存在修改，无法切换到固定版本 $commit" >&2; exit 1
    fi
    retry_network git -C "$path" fetch --depth 1 origin "$commit"
    git -C "$path" checkout --detach "$commit"
  fi
}
clone_pinned https://github.com/PX4/PX4-Autopilot.git v1.16.0 \
  6ea3539157ca358c70a515878b77077af7d4611d sim/sources/PX4-Autopilot
clone_pinned https://github.com/PX4/px4_msgs.git release/1.16 \
  392e831c1f659429ca83902e66820d7094591410 sim/ros_ws/src/px4_msgs
clone_pinned https://github.com/eProsima/Micro-XRCE-DDS-Agent.git v2.4.3 \
  73622810d984349b80bbac0ef55fc0b694d62222 sim/sources/Micro-XRCE-DDS-Agent
retry_network git -C sim/sources/PX4-Autopilot submodule update --init --recursive --depth 1 --jobs "$JOBS" \
  src/modules/mavlink/mavlink src/drivers/gps/devices src/lib/events/libevents \
  src/lib/heatshrink/heatshrink src/modules/uxrce_dds_client/Micro-XRCE-DDS-Client \
  Tools/simulation/gz > sim/logs/px4-submodules.log 2>&1
# A failed parallel fetch can leave an initialized submodule with HEAD but no
# index or checked-out files. Git then skips it on retry when HEAD already matches.
# Repair only that completely empty state; never reset a user's edited worktree.
git -C sim/sources/PX4-Autopilot submodule foreach --quiet --recursive '
  index=$(git rev-parse --git-path index)
  if [ ! -f "$index" ] && [ -z "$(find . -mindepth 1 -maxdepth 1 ! -name .git -print -quit)" ]; then
    git checkout HEAD -- .
  fi
' >> sim/logs/px4-submodules.log 2>&1
echo '编译 DDS 通信代理…'
# Jazzy ships Fast-DDS 2.14 and Fast-CDR 2.2, matching agent 2.4.3.
# Disable optional agent logging to avoid spdlog/fmt 9 formatter incompatibility.
cmake -S sim/sources/Micro-XRCE-DDS-Agent -B sim/build/agent \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$ROOT/sim/install/agent" \
  -DUAGENT_SUPERBUILD=OFF -DUAGENT_USE_SYSTEM_FASTDDS=ON -DUAGENT_USE_SYSTEM_FASTCDR=ON \
  -DUAGENT_LOGGER_PROFILE=OFF -DUAGENT_P2P_PROFILE=OFF > sim/logs/agent-build.log 2>&1
cmake --build sim/build/agent -j "$JOBS" >> sim/logs/agent-build.log 2>&1
cmake --install sim/build/agent >> sim/logs/agent-build.log 2>&1
echo '编译 PX4 SITL 与 Gazebo 插件…'
python3 src/PX4_Control/px4_web_control/configure_px4_telemetry.py sim/sources/PX4-Autopilot
if [[ -f sim/sources/PX4-Autopilot/build/px4_sitl_default/CMakeCache.txt ]]; then
  # Re-detect optional plugins when the container/system dependencies change.
  cmake -S sim/sources/PX4-Autopilot -B sim/sources/PX4-Autopilot/build/px4_sitl_default \
    > sim/logs/px4-configure.log 2>&1
fi
make -C sim/sources/PX4-Autopilot -j"$JOBS" px4_sitl_default > sim/logs/px4-build.log 2>&1
echo '编译 px4_msgs…'
export CMAKE_BUILD_PARALLEL_LEVEL="$JOBS" MAKEFLAGS="-j$JOBS"
colcon --log-base sim/ros_ws/log build --base-paths sim/ros_ws/src \
  --build-base sim/ros_ws/build --install-base sim/ros_ws/install \
  --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release > sim/logs/messages-build.log 2>&1
echo '部署完成。分别运行 ./scripts/px4_sim.sh start 和 ./scripts/px4_web.sh start，然后打开 http://127.0.0.1:8765'
