#!/usr/bin/env bash
# Prepare the native flight-control stack on the aircraft companion computer.
#
# Installs only the pieces the real-aircraft path needs:
#   ROS 2 Jazzy + pymavlink (default), or px4_msgs + DDS Agent (--transport dds)
# It never builds PX4 SITL or Gazebo.  Run it on the Orin / companion computer
# with the flight controller connected later; it does not open the serial port.
set -eo pipefail
ROOT=$(cd -P "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
cd "$ROOT"
TRANSPORT=${UAL_PX4_TRANSPORT:-mavlink}
if [[ $# == 2 && $1 == --transport ]]; then TRANSPORT=$2; elif [[ $# != 0 ]]; then
  echo '用法：setup_px4_flight.sh [--transport mavlink|dds]' >&2; exit 2
fi
case "$TRANSPORT" in mavlink|dds) ;; *) echo '不支持的飞控后端' >&2; exit 2 ;; esac

source /etc/os-release
if [[ "${ID:-}" != ubuntu || "${VERSION_CODENAME:-}" != noble ]]; then
  echo '机载控制链按 Ubuntu 24.04 Noble / ROS 2 Jazzy 准备。' >&2
  exit 1
fi
case "$(uname -m)" in
  x86_64|aarch64) ;;
  *) echo "不支持的架构：$(uname -m)" >&2; exit 1 ;;
esac
sudo -n true 2>/dev/null || {
  echo '需要 sudo 安装编译依赖；请在本机终端先执行一次 sudo -v。' >&2
  exit 1
}

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo '未检测到 ROS 2 Jazzy，先安装官方基础环境…'
  sudo -E bash "$ROOT/tools/install_jazzy.sh"
fi

if ! id -nG "$USER" | tr ' ' '\n' | grep -qx dialout; then
  sudo -E usermod -aG dialout "$USER"
  echo "已将 $USER 加入 dialout；重新登录或重连 SSH 后串口权限生效。"
fi
if [[ "$TRANSPORT" == mavlink ]]; then
  sudo -E apt-get update
  sudo -E apt-get install --no-remove --no-install-recommends -y \
    python3-venv python3-pip python3-aiohttp psmisc
  mkdir -p sim/logs sim/runtime
  python3 -m venv --system-site-packages sim/venv
  sim/venv/bin/python -m pip install -r src/PX4_Control/requirements_px4_flight.txt
  echo 'USB MAVLink 机载依赖已准备；无需 px4_msgs 或 DDS Agent。'
  echo '先检查遥测：./scripts/px4_flight.sh start --read-only'
  exit 0
fi
echo '安装 DDS Agent 编译依赖…'
sudo -E apt-get update
sudo -E apt-get install --no-remove --no-install-recommends -y \
  build-essential cmake git python3-colcon-common-extensions \
  libasio-dev libtinyxml2-dev libspdlog-dev libxml2-utils python3-aiohttp

source /opt/ros/jazzy/setup.bash
JOBS=${UAL_BUILD_JOBS:-2}
# Match the firmware installed on the aircraft. Override both values when the
# flight controller runs a different PX4 release.
PX4_MSGS_REF=${PX4_MSGS_REF:-release/1.17}
PX4_MSGS_COMMIT=${PX4_MSGS_COMMIT:-86d8239e962f6939e05c3737784f60c02fa884db}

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

mkdir -p sim/sources sim/ros_ws/src sim/build sim/install sim/logs
before=$(git -C sim/ros_ws/src/px4_msgs rev-parse HEAD 2>/dev/null || true)
clone_pinned https://github.com/PX4/px4_msgs.git "$PX4_MSGS_REF" \
  "$PX4_MSGS_COMMIT" sim/ros_ws/src/px4_msgs
after=$(git -C sim/ros_ws/src/px4_msgs rev-parse HEAD)
if [[ "$before" != "$after" ]]; then
  # Generated interfaces from another PX4 release must not be reused.
  rm -rf sim/ros_ws/build/px4_msgs sim/ros_ws/install/px4_msgs
fi
clone_pinned https://github.com/eProsima/Micro-XRCE-DDS-Agent.git v2.4.3 \
  73622810d984349b80bbac0ef55fc0b694d62222 sim/sources/Micro-XRCE-DDS-Agent

echo '编译 px4_msgs…'
colcon --log-base sim/ros_ws/log build --base-paths sim/ros_ws/src \
  --packages-select px4_msgs \
  --build-base sim/ros_ws/build --install-base sim/ros_ws/install \
  --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

echo '编译 Micro-XRCE-DDS Agent…'
cmake -S sim/sources/Micro-XRCE-DDS-Agent -B sim/build/agent \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$ROOT/sim/install/agent" \
  -DUAGENT_SUPERBUILD=OFF -DUAGENT_USE_SYSTEM_FASTDDS=ON -DUAGENT_USE_SYSTEM_FASTCDR=ON \
  -DUAGENT_LOGGER_PROFILE=OFF -DUAGENT_P2P_PROFILE=OFF
cmake --build sim/build/agent -j "$JOBS"
cmake --install sim/build/agent

echo '机载控制链依赖已就绪：'
echo "  px4_msgs: $ROOT/sim/ros_ws/install/setup.bash"
echo "  agent:    $ROOT/sim/install/agent/bin/MicroXRCEAgent"
echo '下一步：接好 TELEM 串口，运行 ./scripts/px4_flight.sh start --transport dds --device <串口> --baud <波特率>'
