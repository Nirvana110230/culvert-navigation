#!/usr/bin/env bash
# Post-run automatic loop closure and inertial/shared-plane optimization.
set -eo pipefail
run=$(realpath -e -- "${1:?用法: ./optimize.sh 现场RUN [静止起秒 静止止秒 ...]}")
shift
(( $# % 2 == 0 )) || { echo "静止窗须成对给出，以本次首个 LIO 为零点" >&2; exit 2; }
python3 - "$run" <<'PY'
import json, sys
from pathlib import Path
run=Path(sys.argv[1])
if not json.loads((run/'frontend/result.json').read_text()).get('ok'):
    raise SystemExit('前端尚未正常收尾')
PY
base=/data/robot/livo_pgo_dev/candidate_z_20261128
source "$base/env.sh"
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="/data/robot/livo_pgo_dev/backend_dev/pydeps:${PYTHONPATH:-}"
out=$(mktemp -d "$run/global_optimization_XXXXXXXX")
front="$run/frontend"
echo "第五轮离线优化输出 $out"
python3 "$base/tools/imu_velocity_balance.py" "$run/raw_bag" "$front" "$out/imu.json" --static "$@"
python3 "$base/backend/run.py" --index "$front/keyframes/index.csv" --gravity "$front/gravity_events.jsonl" --mode automatic --out "$out/pgo"
python3 "$base/backend/structure_run.py" --base "$out/pgo" --imu "$out/imu.json" --out "$out/structure"
echo "地图、彩色地图与优化轨迹位于 $out/structure"
