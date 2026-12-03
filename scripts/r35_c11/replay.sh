#!/usr/bin/env bash
# Run the frozen P1 once and feed both optional managers the same new full fixes.
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd -P)
root=$(cd -- "$here/../.." && pwd -P)
visit=$(realpath -e -- "${1:?recorded field run required}")
shift
slice=()
compare=()
baseline=0
baseline_compare=0
gravity="$visit/frontend/gravity_events.jsonl"
while (( $# )); do
  case "$1" in
    --seconds) slice=(--seconds "${2:?prefix duration required}"); shift 2 ;;
    --compare) compare=(--manager c1 --manager c11); shift ;;
    --baseline) baseline=1; shift ;;
    --baseline-compare) baseline=1; baseline_compare=1; shift ;;
    --gravity) gravity=$(realpath -e -- "${2:?recorded P1 gravity required}"); shift 2 ;;
    *) echo "Unknown argument $1" >&2; exit 2 ;;
  esac
done

[[ $(uname -m) == aarch64 && $(hostname) == orangepi5ultra && $(id -un) == orangepi ]]
history=/data/robot/navigation_dev/r3_20261129
base=/data/robot/navigation_dev/r35_c11_followup_20261203
ws=/home/orangepi/culvert_navigation_ws
frontend=/data/robot/livo_pgo_dev/candidate_z_20261128
deps=/data/robot/livo_pgo_dev/backend_dev/pydeps
elf=/data/robot/livo_pgo_dev/visual_fusion_repair_20261130/affine/fastlivo_mapping
elf_sha=bfa5d83f765c2319e85bdc69b905654a0e9f9fdd964ad6b363b593f1498a5ce5
config="$visit/frontend/resolved.yaml"
config_sha=803f4b6445a6386c0af0fc9c1ee75792bdda0470bae34ecf05e710f22b0e1581
player="$ws/scripts/play_measurement_clock.py"
loc_ws=$root
if (( baseline )); then
  loc_ws="$ws/p1_r34_field_20261201"
  compare=(--manager c1)
  if (( baseline_compare )); then compare+=(--manager c11_default --manager c11); fi
fi
localizer="$loc_ws/install/culvert_localization/lib/culvert_localization/localizer_r3"
[[ $(findmnt -no TARGET --target /data) == /data ]]
test "$(df -B1 --output=avail /data | tail -1)" -gt 2147483648
test -x "$localizer"
printf '%s  %s\n' "$elf_sha" "$elf" "$config_sha" "$config" | sha256sum -c -
# The shared measurement-clock player admits domain 83 only.
exec 9<>"$history/domain83.lock"
flock -n 9 || { echo 'Replay domain 83 is in use' >&2; exit 3; }
mkdir -p "$base"/{bags,runs}
label=r35
if (( baseline )); then label=r34_c1; fi
if (( baseline_compare )); then label=r34_same_bag; fi
out=$(mktemp -d "$base/runs/${label}_XXXXXXXX")
printf '%s\n' "$out"
declare -a owned=()
cleanup() {
  local p
  for p in "${owned[@]}"; do kill -INT "$p" 2>/dev/null || true; done
  for p in "${owned[@]}"; do wait "$p" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'date -u +%FT%TZ > "$out/interrupted"; exit 130' HUP INT TERM

unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
unset FAST_LIVO_KEYFRAMES FAST_LIVO_DIAGNOSTICS_DIR FAST_LIVO2_OFFLINE_BAG FAST_LIVO_KF_INTERVAL_S
unset FAST_LIVO_KF_DISTANCE_M FAST_LIVO_KF_ANGLE_DEG LIVO_PROBE_FIXED_EXPOSURE_US
source "$frontend/env.sh"
source "$ws/r3_20261129/install/local_setup.bash"
source "$loc_ws/install/local_setup.bash"
if (( ${#compare[@]} )); then source "$ws/continuous_20261202/install/local_setup.bash"; fi
export ROS_DOMAIN_ID=83 ROS_LOCALHOST_ONLY=1 ROS2CLI_NO_DAEMON=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=4 OMP_MAX_ACTIVE_LEVELS=1 OMP_DYNAMIC=FALSE
export PYTHONDONTWRITEBYTECODE=1 MALLOC_ARENA_MAX=2 FAST_LIVO_STRICT_WINDOWS=1
export PYTHONPATH="$frontend/runtime:$deps:${localizer%/*}:${PYTHONPATH:-}"
mkdir -p "$out"/{Log/result,roslog}
export ROS_LOG_DIR="$out/roslog" ROS_HOME="$out/roshome"
export FAST_LIVO2_GRAVITY_DIR="$out" FAST_LIVO2_SESSION_ID="${out##*/}"
export FAST_LIVO2_CONFIG_SHA256="$config_sha" FAST_LIVO2_ALGORITHM_SHA256="$elf_sha"
cd "$out"

bag=$(python3 "$root/scripts/field/replay_bag.py" "$visit/raw_bag" \
    --parent "$base/bags" --skip-source-shard-hashes "${slice[@]}")
cp "$bag/slice.json" .
python3 "$root/scripts/field/localize_config.py" "$out"
cmp "$visit/entry_used.json" entry_used.json
python3 - "$config" "$baseline" <<'PY'
from pathlib import Path
import sys
import yaml

source = yaml.safe_load(Path(sys.argv[1]).read_bytes())
source['/**']['ros__parameters']['use_sim_time'] = True
Path('resolved.yaml').write_text(yaml.safe_dump(source, sort_keys=False))
local = Path('localizer.yaml')
candidate = yaml.safe_load(local.read_bytes())
params = candidate['culvert_localization_r3']['ros__parameters']
params['use_sim_time'] = True
if sys.argv[2] == '0':
    params['r35_enabled'] = True
local.write_text(yaml.safe_dump(candidate, sort_keys=False))
PY
state_files=("${localizer%/*}/r34_state.py" "${localizer%/*}/r3_workers.py")
if (( ! baseline )); then state_files+=("${localizer%/*}/r35_state.py"); fi
sha256sum "$elf" "$config" "$player" "$localizer" "${state_files[@]}" \
    "$here"/{replay.sh,observe_replay.py} resolved.yaml localizer.yaml > input_sha256.txt
ldd "$elf" > frontend_ldd.txt
if grep -q 'not found' frontend_ldd.txt; then exit 1; fi
python3 - <<'PY' > graph_preflight.json
import json
import time
import rclpy
rclpy.init()
node = rclpy.create_node('r35_replay_preflight')
time.sleep(1.5)
names = sorted(node.get_node_names())
print(json.dumps(dict(domain=83, nodes=names)))
assert names == [node.get_name()], names
node.destroy_node()
rclpy.shutdown()
PY

start_manager() {
  local tag=$1 workspace=$2 note="manager_$1.yaml" exe
  exe="$workspace/install/culvert_livo_adapter/lib/culvert_livo_adapter/culvert_continuous_localization_node"
  python3 - "$workspace/src/culvert_livo_adapter/config/continuous_replay.yaml" "$gravity" "$note" "$tag" <<'PY'
import json
from pathlib import Path
import sys
import yaml
params_path, gravity_path, target = map(Path, sys.argv[1:4])
params = yaml.safe_load(params_path.read_bytes())['culvert_continuous_localization']['ros__parameters']
events = [json.loads(line) for line in gravity_path.read_text().splitlines()]
vector = next(event['gravity_camera_init_m_s2'] for event in events if event['event'] == 'initialized')
params.update(p1_world_gravity=vector, use_sim_time=True)
assert params['profile'] == 'replay' and params['enable_live_motion'] is False
if sys.argv[4] == 'c11':
    params['allow_delayed_replay_p1'] = True
target.write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
PY
  sha256sum "$exe" "$note" "$gravity" >> input_sha256.txt
  ldd "$exe" > "manager_$tag.ldd.txt"
  if grep -q 'not found' "manager_$tag.ldd.txt"; then return 1; fi
  taskset -c 0-3 "$exe" --ros-args --params-file "$note" -r "__node:=continuous_$tag" \
    -r "/tf:=/comparison/$tag/tf" -r "/tf_static:=/comparison/$tag/tf_static" \
    -r "/culvert/odom:=/comparison/$tag/culvert/odom" \
    -r "/culvert/localization/status:=/comparison/$tag/culvert/localization/status" \
    -r "/diagnostics:=/comparison/$tag/diagnostics" \
    -r "/culvert/localization/reset_global:=/comparison/$tag/reset_global" > "manager_$tag.log" 2>&1 &
  owned+=("$!")
}

taskset -c 0-3 python3 -u "$here/observe_replay.py" "$out" "${compare[@]}" > observer.log 2>&1 &
observer=$!
owned+=("$observer")
for i in {1..100}; do [[ -f observer.ready ]] && break; kill -0 "$observer"; sleep .1; done
test -f observer.ready
if (( ${#compare[@]} )); then
  start_manager c1 "$ws/continuous_20261202"
  if (( baseline_compare )); then start_manager c11_default "$ws/c11_final_20261203"; fi
  if (( ! baseline || baseline_compare )); then start_manager c11 "$ws/c11_final_20261203"; fi
fi
taskset -c 2-7 "$localizer" --ros-args --params-file localizer.yaml > localizer.log 2>&1 &
locator=$!
owned+=("$locator")
for i in {1..300}; do [[ -f localizer.ready ]] && break; kill -0 "$locator"; sleep .1; done
test -f localizer.ready
taskset -c 4-7 nice -n 5 "$elf" --ros-args --disable-external-lib-logs --params-file resolved.yaml > p1.log 2>&1 &
mapper=$!
owned+=("$mapper")
taskset -c 0-3 python3 -u "$player" "$out" --bag "$bag" --rate 1 > playback.log 2>&1 &
playing=$!
owned+=("$playing")
while kill -0 "$playing" 2>/dev/null; do
  for pid in "${owned[@]}"; do
    if [[ $pid != "$playing" ]]; then kill -0 "$pid"; fi
  done
  sleep .5
done
wait "$playing"
sleep 1.2
kill -INT "$observer"
wait "$observer"
test -s gravity_events.jsonl
date -u +%FT%TZ > completed
printf 'Completed %s\n' "$out"
