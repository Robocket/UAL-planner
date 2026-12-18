#!/usr/bin/env bash
# Run after build_lrcp_vins.sh. No installation into /usr or Python.
set -eo pipefail
cd "$(dirname "$0")/.."
source scripts/lrcp_window.sh
bash scripts/lrcp_threads_patch.sh
src="$HOME/DDD/UAL-deploy/vio/cuda-src"
mkdir -p "$src"
(
    cd "$src"
    for name in opencv opencv_contrib; do
        if [[ ! -f "$name.tar.gz" ]]; then
            curl --fail --location --retry 3 -o "$name.tar.gz.part" "https://codeload.github.com/opencv/$name/tar.gz/refs/tags/4.13.0"
            mv "$name.tar.gz.part" "$name.tar.gz"
        fi
    done
    sha256sum -c <<'HASH'
1d40ca017ea51c533cf9fd5cbde5b5fe7ae248291ddf2af99d4c17cf8e13017d  opencv.tar.gz
1e0077a4fd2960a7d2f4c9e49d6ba7bb891cac2d1be36d7e8e47aa97a9d1039b  opencv_contrib.tar.gz
HASH
    tar xf opencv.tar.gz opencv-4.13.0/{LICENSE,modules/core/include/opencv2/core/cuda}
    tar xf opencv_contrib.tar.gz opencv_contrib-4.13.0/{LICENSE,modules/cudev/include,modules/cudaoptflow/src/cuda/pyrlk.cu,modules/cudawarping/src/cuda/pyr_down.cu}
    # The adapter instantiates only the 21x21 mono8 specializations.
    sed '/^    template class pyrLK_caller/d' opencv_contrib-4.13.0/modules/cudaoptflow/src/cuda/pyrlk.cu > lk.inc
    sed '/template void pyrDown_gpu/d' opencv_contrib-4.13.0/modules/cudawarping/src/cuda/pyr_down.cu > down.inc
)
export CMAKE_BUILD_PARALLEL_LEVEL="${VIO_JOBS:-3}"
export MAKEFLAGS="-j$CMAKE_BUILD_PARALLEL_LEVEL"
./scripts/build_jazzy.sh --build-base "build/jazzy-cuda$suffix" --install-base "install/jazzy-cuda$suffix" \
    --base-paths src/LRCP_VINS --packages-select ual_lrcp_vins \
    --cmake-args "-DUAL_WINDOW_SIZE=${VIO_WINDOW:-10}" "-DVIO_CUDA_SRC=$src" -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=ON
test -x "install/jazzy-cuda$suffix"/ual_lrcp_vins/lib/ual_lrcp_vins/vins_node
