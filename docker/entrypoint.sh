#!/usr/bin/env bash
set -eo pipefail
cd /workspace/UAL-planner
if [[ $(id -u) == 0 ]]; then
    uid=${UAL_UID:-1000}
    gid=${UAL_GID:-1000}
    if [[ ! $uid =~ ^[0-9]+$ || ! $gid =~ ^[0-9]+$ || $uid == 0 ]]; then
        echo 'UAL_UID/UAL_GID 必须为普通用户的数字 UID/GID。' >&2
        exit 2
    fi
    # These paths are dedicated Docker volumes, not the host build/venv trees.
    for dir in "$HOME" build install log sim .venv-yolo; do
        mkdir -p "$dir"
        chown "$uid:$gid" "$dir"
    done
    exec gosu "$uid:$gid" "$0" "$@"
fi
source /opt/ros/jazzy/setup.bash
if [[ -f install/jazzy/setup.bash ]]; then source install/jazzy/setup.bash; fi
exec "$@"
