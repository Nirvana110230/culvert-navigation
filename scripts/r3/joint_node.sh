#!/usr/bin/env bash
set -eo pipefail
tools_dir=$(cd "$(dirname "$0")" && pwd -P)
mapdir=${R3_MAP:-/data/robot/navigation_dev/r3_20261129/map}
entry=${R3_ENTRY:-"$mapdir/entry_second_multi.json"}
extra=()
if [[ $(basename "$R3_BAG") == round3_74 ]]; then
  extra+=(--same-bag-c-trajectory /data/robot/maps/fast_livo2/runs/corridor03_20261128T072245Z_tzunG9/full_z_5R7iGB/structure/trajectory_after.tum)
fi
python3 "$tools_dir/joint_config.py" "$R3_RUN" "$mapdir/manifest.json" "$entry" "${R3_BACKEND:-gicp}" "${extra[@]}"
exec "$R3_BOARD_WS/install/culvert_localization/lib/culvert_localization/localizer_r3" \
    --ros-args --params-file "$R3_RUN/localizer.yaml"
