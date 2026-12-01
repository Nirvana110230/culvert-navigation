#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd -P)
baseline=/home/orangepi/culvert_navigation_ws/r3_20261129
test "$root" != "$baseline"
test "$(uname -m)" = aarch64
source /opt/ros/humble/setup.bash
source "$baseline/install/local_setup.bash"
cd "$root"
colcon build --base-paths src --packages-select culvert_localization --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS=-fno-fast-math
colcon test --packages-select culvert_localization --return-code-on-test-failure
colcon test-result --test-result-base build/culvert_localization --verbose
