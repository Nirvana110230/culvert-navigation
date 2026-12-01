#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd -P)
source /opt/ros/humble/setup.bash
underlay=${R34_REGISTRATION_WS:-/home/orangepi/culvert_navigation_ws/r3_20261129}
source "$underlay/install/local_setup.bash"
deps=${R34_PYDEPS:-/data/robot/livo_pgo_dev/backend_dev/pydeps}
export PYTHONPATH="$deps:${PYTHONPATH:-}"
export OPENBLAS_NUM_THREADS=1
cd "$root"
colcon build --executor sequential --base-paths src/culvert_localization \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
ctest --test-dir build/culvert_localization --output-on-failure
