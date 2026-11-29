#!/usr/bin/env bash
# 同一新回放原始 Bag 冻结索引，两次分别启动独立的数值工作进程。
set -eo pipefail
base=/data/robot/navigation_dev/r3_20261129
ws=/home/orangepi/culvert_navigation_ws/r3_20261129
prefix=/home/orangepi/culvert_navigation_ws/r2_runs/run_kxRymzMm/prefix
source_run=$(realpath -e "${1:?completed front-end run}")
[[ $source_run == "$base"/runs/* ]]
test -f "$source_run/completed"
test "$(findmnt -no TARGET --target "$base")" = /data
test "$(uname -m)" = aarch64 && test "$(hostname)" = orangepi5ultra && test "$(id -un)" = orangepi
exec 9>"$base/domain83.lock"
flock -n 9 || { echo '板端正在联合回放' >&2; exit 3; }
test ! -e "$base/active.tsv"
map="$base/map/manifest.json"
entry="$base/map/entry_second.json"
index="$source_run/freeze/frames.csv"
driver="$ws/scripts/r3/frozen_match.py"
server="$ws/install/culvert_registration/lib/culvert_registration/registration_server"
export LD_LIBRARY_PATH="$prefix/lib:${LD_LIBRARY_PATH:-}"
export OMP_NUM_THREADS=2 OMP_MAX_ACTIVE_LEVELS=1 OMP_DYNAMIC=FALSE OPENBLAS_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1
mkdir -p "$base/paired"
out=$(mktemp -d "$base/paired/long_raw_common_XXXXXXXX")
echo "$out"
cd "$out"
sha256sum "$0" "$driver" "$ws/src/culvert_localization/scripts/localization_io.py" "$server" \
 "$prefix/lib/libsmall_gicp.so" "$map" "$entry" "$index" "$source_run/freeze/SHA256SUMS" > identities.sha256
ldd "$server" > worker_ldd.txt
if grep -q 'not found' worker_ldd.txt; then exit 1; fi
(cd "$source_run/freeze" && sha256sum --quiet -c SHA256SUMS)
date -u --iso-8601=seconds > start_utc
for backend in gicp icp; do
  python3 "$driver" "$map" "$entry" "$index" "$out/$backend.jsonl" --server "$server" \
    --backend "$backend" --policy common --radius 8 --stride 8 --budget-ms 500
done
sha256sum gicp.jsonl icp.jsonl > output.sha256
date -u --iso-8601=seconds > finish_utc
touch completed
wc -l gicp.jsonl icp.jsonl
