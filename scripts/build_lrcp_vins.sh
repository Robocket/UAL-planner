#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source scripts/lrcp_window.sh
backend="$HOME/DDD/UAL-deploy/vio/backend"
patch="$PWD/src/LRCP_VINS/jazzy.patch"
revision=7529ae191f30771eedc9047556278377d89084dd
if [[ ! -e "$backend" ]]; then
    mkdir -p "$(dirname "$backend")"
    git clone --depth 1 https://github.com/cannnnxu/VINS-Fusion-ROS2-jazzy.git "$backend"
    if [[ $(git -C "$backend" rev-parse HEAD) != "$revision" ]]; then
        git -C "$backend" fetch --depth 1 origin "$revision"
        git -C "$backend" checkout --detach "$revision"
    fi
fi
(
    cd "$backend"
    perf="${patch%/*}/latency.patch"
    if git apply --reverse --check "$perf" 2>/dev/null; then
        echo "VINS latency patch present"
    else
        if ! git apply --reverse --check "$patch" 2>/dev/null; then
            git apply --check "$patch"
            git apply "$patch"
        fi
        git apply --check "$perf"
        git apply "$perf"
    fi
)
bash scripts/lrcp_threads_patch.sh
export MAKEFLAGS="-j${VIO_JOBS:-3}"
export CMAKE_BUILD_PARALLEL_LEVEL="${VIO_JOBS:-3}"
./scripts/build_jazzy.sh --build-base "build/jazzy$suffix" --install-base "install/jazzy$suffix" --base-paths src/LRCP_VINS --packages-select ual_lrcp_vins \
    --cmake-args "-DUAL_WINDOW_SIZE=${VIO_WINDOW:-10}" -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON
test -x "install/jazzy$suffix"/ual_lrcp_vins/lib/ual_lrcp_vins/vins_node
