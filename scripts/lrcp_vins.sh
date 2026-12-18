#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
export ROS_DOMAIN_ID="${VIO_DOMAIN:-86}"
if [[ "${1:-}" == test ]]; then export ROS_DOMAIN_ID="${VIO_TEST_DOMAIN:-87}"; fi
export LD_LIBRARY_PATH="$HOME/DDD/UAL-deploy/vio/deps/usr/lib/$(gcc -dumpmachine):${LD_LIBRARY_PATH:-}"
export OPENBLAS_NUM_THREADS=1
exec /usr/bin/python3 src/LRCP_VINS/run.py "$@"
