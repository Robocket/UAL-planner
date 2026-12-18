#!/usr/bin/env bash
set -eo pipefail
dir="$(cd "$(dirname "$0")/.." && pwd)/src/LRCP_VINS"
cd "$HOME/DDD/UAL-deploy/vio/backend"
# Ceres evaluates factors concurrently. Remove unused shared timing writes.
for patch in "$dir/threads.patch" "$dir/factor_timing.patch" "$dir/window_profile.patch" "$dir/window.patch"; do
    if ! git apply --reverse --check "$patch" 2>/dev/null; then
        git apply --check "$patch"
        git apply "$patch"
    fi
done
