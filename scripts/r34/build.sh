#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd -P)
source /opt/ros/humble/setup.bash
cd "$root"
colcon build --executor sequential --base-paths src --packages-select culvert_localization \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
ctest --test-dir build/culvert_localization --output-on-failure
