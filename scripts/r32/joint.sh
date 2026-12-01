#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd -P)
base=/data/robot/navigation_dev/r3_20261129
taskset -c 0-3 nice -n 10 python3 "$R3_BOARD_WS/scripts/r31/observe.py" "$R3_RUN" "$$" >"$R3_RUN/observer.log" 2>&1 &
python3 "$R3_BOARD_WS/scripts/r3/joint_config.py" "$R3_RUN" "$base/map/manifest.json" "$base/map/entry_second_multi.json" gicp
lib="$root/install/culvert_localization/lib/culvert_localization"
sha256sum "$lib"/{localizer_r3,localization_state.py,corridor_geometry.py} "$root/configs/corridor03_wall_axes.npz" >"$R3_RUN/r32_identity.txt"
exec "$lib/localizer_r3" --ros-args --params-file "$R3_RUN/localizer.yaml" -p corridor_atlas:="$root/configs/corridor03_wall_axes.npz"
