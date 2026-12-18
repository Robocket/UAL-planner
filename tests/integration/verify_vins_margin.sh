#!/usr/bin/env bash
# Link the exact marginalization object from a completed Jazzy build.
set -eo pipefail
cd "$(dirname "$0")/../.."
source /opt/ros/jazzy/setup.bash
build="build/${1:-jazzy}/ual_lrcp_vins"
obj="$build/CMakeFiles/vins_node.dir"
flags="$obj/flags.make"
read -ra includes <<< "$(sed -n 's/^CXX_INCLUDES = //p' "$flags")"
read -ra defines <<< "$(sed -n 's/^CXX_DEFINES = //p' "$flags")"
mapfile -t objects < <(find "$obj" -name marginalization_factor.cpp.o)
[[ ${#objects[@]} == 1 ]]
out=$(mktemp -d)
deps="$HOME/DDD/UAL-deploy/vio/deps/usr/lib/$(gcc -dumpmachine)"
export LD_LIBRARY_PATH="$deps:$LD_LIBRARY_PATH"
g++ -std=c++17 -O1 "${includes[@]}" "${defines[@]}" -I"$HOME/DDD/UAL-deploy/vio/backend/vins/src" \
    tests/integration/verify_vins_margin.cpp "${objects[0]}" -L"$deps" \
    -L/opt/ros/jazzy/lib -lceres -lglog -lrcutils -pthread -o "$out/verify"
"$out/verify"
