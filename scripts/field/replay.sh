#!/usr/bin/env bash
# 从现场 RUN 的原始 Bag、冻结入口及实际 P1 配置启动本机域 83 的联合回放。
set -eo pipefail
if [[ $# != 1 && $# != 3 ]] || [[ $# == 3 && $2 != --seconds ]]; then
  echo "用法: bash $0 现场RUN [--seconds 秒数]" >&2
  exit 2
fi
field=$(cd "$(dirname "$0")" && pwd -P)
visit=$(realpath -e -- "$1")
shift
base=/data/robot/navigation_dev/r3_20261129
candidate=/home/orangepi/culvert_navigation_ws/r34_20261201
deps=/data/robot/livo_pgo_dev/backend_dev/pydeps
[[ $(uname -m) == aarch64 && $(hostname) == orangepi5ultra && $(id -un) == orangepi ]]
[[ $(findmnt -no TARGET --target "$base") == /data ]]
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export R3_ENTRY="$visit/entry_used.json" R3_LIVE_CONFIG="$visit/frontend/resolved.yaml"
export R3_FRONTEND_ELF=/data/robot/livo_pgo_dev/visual_fusion_repair_20261130/affine/fastlivo_mapping
export R3_FRONTEND_SHA=bfa5d83f765c2319e85bdc69b905654a0e9f9fdd964ad6b363b593f1498a5ce5
export R34_ENABLED=1 R34_PARALLEL_SEARCH=1 R34_WINDOW_S=1.65 R3_RATE=1 R3_EXTRA_READY_FILE=localizer.ready
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
unset R33_SERVER R33_WALL_ATLAS R3_FREEZE_FROM_S STUDY_MUTE_VISION STUDY_PREFIX_SECONDS STUDY_GEOMETRY_ONLY
unset FAST_LIVO_KF_INTERVAL_S FAST_LIVO_KF_DISTANCE_M FAST_LIVO_KF_ANGLE_DEG LIVO_PROBE_FIXED_EXPOSURE_US
unset FAST_LIVO2_OFFLINE_BAG FAST_LIVO_KEYFRAMES FAST_LIVO_DIAGNOSTICS_DIR FAST_LIVO2_GRAVITY_DIR
unset FAST_LIVO2_SESSION_ID FAST_LIVO2_CONFIG_SHA256 FAST_LIVO2_ALGORITHM_SHA256
export FAST_LIVO_STRICT_WINDOWS=1
test -d "$visit/raw_bag"
echo "803f4b6445a6386c0af0fc9c1ee75792bdda0470bae34ecf05e710f22b0e1581  $R3_LIVE_CONFIG" | sha256sum -c -
echo "$R3_FRONTEND_SHA  $R3_FRONTEND_ELF" | sha256sum -c -
PYTHONPATH="$field:$candidate/scripts/r3:$candidate/src/culvert_localization/scripts:$deps" python3 - "$R3_ENTRY" <<'PY'
import json, sys
from pathlib import Path
from localize_config import ATLAS, PCD, SERVER, build_entry, check
if json.loads(Path(sys.argv[1]).read_bytes()) != build_entry():
    raise ValueError("field entry differs from the frozen third-visit seed")
for path in (ATLAS, PCD, SERVER):
    check(path)
PY
view=$(python3 "$field/replay_bag.py" "$visit/raw_bag" "$@")
echo "回放 Bag 视图 $view"
label="r34_${view##*/}"
bash "$candidate/scripts/r3/frontend_replay.sh" "$view" "$label" "$candidate/scripts/r33/joint.sh" &
pid=$!
trap 'kill -TERM "$pid" 2>/dev/null || true; wait "$pid" || true; exit 130' HUP TERM INT
wait "$pid"
trap - HUP TERM INT
runs=("$base"/runs/"$label"_????????)
[[ ${#runs[@]} == 1 && -f ${runs[0]}/completed ]]
run=${runs[0]}
PYTHONPATH="$deps" python3 "$field/replay_evaluate.py" "$run" "$run/evaluation"
sha256sum "$field"/replay{.sh,_bag.py,_evaluate.py} "$field/localize_config.py" >"$run/field_replay_identity.sha256"
printf '完成回放 %s\n评价 %s/evaluation/metrics.json\n' "$run" "$run"
