#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd -P)
base=/data/robot/navigation_dev/r3_20261129
prior=/data/robot/maps/fast_livo2/runs/corridor03_20261128T072245Z_tzunG9/full_z_5R7iGB/structure/trajectory_after.tum
prior_sha=51e37f2e04c92d4fdeef92fc719ee52a653dd716445272f36d6bff16a6124dac
lib="$root/src/culvert_localization/scripts"
server="${R33_SERVER:-$R3_BOARD_WS/install/culvert_registration/lib/culvert_registration/registration_server}"
deps=/data/robot/livo_pgo_dev/backend_dev/pydeps
atlas="${R33_WALL_ATLAS:-/home/orangepi/culvert_navigation_ws/r32_20261129/configs/corridor03_wall_axes.npz}"
export PYTHONPATH="$lib:$deps:${PYTHONPATH:-}"
export OPENBLAS_NUM_THREADS=1
taskset -c 0-3 nice -n 10 python3 "$root/scripts/r31/observe.py" "$R3_RUN" "$$" >"$R3_RUN/observer.log" 2>&1 &
python3 "$R3_BOARD_WS/scripts/r3/joint_config.py" "$R3_RUN" "$base/map/manifest.json" "${R3_ENTRY:?}" gicp
cp "$R3_BAG/slice.json" "$R3_RUN/slice.json"
files=("$lib"/{localizer_r3,localization_io,localization_state,r3_workers,r33_state,place_evidence}.py
       "$atlas" "$server" "$base/map/manifest.json" "$prior")
if [[ ${R34_ENABLED:-0} == 1 ]]; then
  files+=("$lib"/{r34_state,r34_submap}.py "$root/scripts/r34/replay.sh" "$root/scripts/r31/observe.py")
  revision=$(git -C "$root" rev-parse --show-toplevel 2>/dev/null || true)
  if [[ $revision == "$root" ]]; then
    revision=$(git -C "$root" rev-parse HEAD)
  else
    revision=$(cat "$root/.r34-source-revision")
  fi
  [[ $revision =~ ^[0-9a-f]{40}$ ]]
  printf '%s\n' "$revision" >"$R3_RUN/r34_revision.txt"
fi
sha256sum "${files[@]}" >"$R3_RUN/r33_identity.txt"
python3 - "$R3_RUN/localizer.yaml" "$atlas" "$prior" "$prior_sha" "$server" <<'PY'
from pathlib import Path
import os
import sys
import yaml

file, atlas, prior, sha, server = sys.argv[1:]
path = Path(file)
config = yaml.safe_load(path.read_text())
params = config['culvert_localization_r3']['ros__parameters']
params.update(r33_enabled=True, prior_trajectory=prior, prior_trajectory_sha=sha,
              corridor_atlas=atlas, server_path=server,
              match_hz=3., budget_ms=520., group_budget_ms=1150., max_stamp_age_s=.65,
              group_max_stamp_age_s=1.02, validity_s=1.05, ready_file='localizer.ready')
if os.environ.get('R34_ENABLED') == '1':
    params.update(r34_enabled=True, r34_window_s=float(os.getenv('R34_WINDOW_S', '1.65')),
                  r34_parallel_search=os.getenv('R34_PARALLEL_SEARCH') == '1')
path.write_text(yaml.safe_dump(config))
PY
exec taskset -c 2-7 python3 "$lib/localizer_r3.py" --ros-args --params-file "$R3_RUN/localizer.yaml"
