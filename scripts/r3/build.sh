#!/usr/bin/env bash
# 在 Orange Pi 的 R3 源码目录中构建，沿用 R2 的固定 small_gicp 前缀。
set -eo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd -P)
prefix=${SMALL_GICP_PREFIX:-/home/orangepi/culvert_navigation_ws/r2_runs/run_kxRymzMm/prefix}
test "$(uname -m)" = aarch64
test -f "$prefix/lib/libsmall_gicp.so"
source /opt/ros/humble/setup.bash
export CMAKE_PREFIX_PATH="$prefix:${CMAKE_PREFIX_PATH:-}"
export CMAKE_BUILD_PARALLEL_LEVEL=2 MAKEFLAGS=-j2
cd "$root"
packages=(culvert_livo_adapter culvert_registration culvert_localization)
if (( $# )); then packages=("$@"); fi
colcon build --executor sequential --base-paths src --packages-select "${packages[@]}" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DCMAKE_CXX_FLAGS=-fno-fast-math -DCMAKE_INSTALL_RPATH="$prefix/lib"
