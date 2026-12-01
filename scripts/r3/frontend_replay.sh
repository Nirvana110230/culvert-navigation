#!/usr/bin/env bash
# 独立 Bag 回放。第三个参数为可选的前台 exec 启动器，继承 R3_RUN、R3_BAG、域 83 和候选依赖。
set -eo pipefail
tools_dir=$(cd "$(dirname "$0")" && pwd -P)
ws=/home/orangepi/culvert_navigation_ws
r3_ws="$ws/r3_20261129"
base=/data/robot/navigation_dev/r3_20261129
frontend=/data/robot/livo_pgo_dev/candidate_z_20261128
live_config=${R3_LIVE_CONFIG:-/data/robot/maps/fast_livo2/runs/corridor03_20261128T072245Z_tzunG9/20261128T072648Z_c05694da93/resolved.yaml}
monitor="$ws/r2_runs/run_kxRymzMm/r2/monitor.py"
bag=$(realpath -e "${1:?Bag directory}")
label=${2:?run label}
[[ $bag == "$base"/bags/* && $label =~ ^[a-zA-Z0-9_-]+$ ]]
test -r "$bag/metadata.yaml" && test -r "$bag/slice.json"
test "$(findmnt -no TARGET --target "$base")" = /data
test "$(df -B1 --output=avail "$base" | tail -1)" -gt 2147483648
test "$(uname -m)" = aarch64 && test "$(hostname)" = orangepi5ultra && test "$(id -un)" = orangepi
extra=""
if [[ -n ${3:-} ]]; then extra=$(realpath -e "$3"); test -x "$extra"; fi
mkdir -p "$base/runs"
exec 9>"$base/domain83.lock"
flock -n 9 || { echo 'R3 domain 83 is busy' >&2; exit 3; }
source "$frontend/env.sh"
source "$r3_ws/install/local_setup.bash"
export ROS_DOMAIN_ID=83 ROS_LOCALHOST_ONLY=1 ROS2CLI_NO_DAEMON=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=4 OMP_MAX_ACTIVE_LEVELS=1 OMP_DYNAMIC=FALSE
export PYTHONDONTWRITEBYTECODE=1 MALLOC_ARENA_MAX=2
export PYTHONPATH="$frontend/runtime:${PYTHONPATH:-}"
export R3_RUN=$(mktemp -d "$base/runs/${label}_XXXXXXXX") R3_BAG="$bag" R3_BOARD_WS="$r3_ws"
run=$R3_RUN
echo "$run"
cd "$run"
active_file="$base/active.tsv"
start_ticks=$(python3 -c 'import sys; print(open("/proc/"+sys.argv[1]+"/stat").read().rsplit(")",1)[1].split()[19])' "$$")
declare -a owned=()
release_pointer(){
  local active_pid active_start active_run
  if [[ -r $active_file ]] && IFS=$'\t' read -r active_pid active_start active_run <"$active_file" &&
     [[ $active_pid == "$$" && $active_start == "$start_ticks" && $active_run == "$run" ]]; then
    rm -f -- "$active_file"
  fi
}
cleanup(){
  for p in "${owned[@]}"; do kill -INT "$p" 2>/dev/null || true; done
  for i in {1..35}; do
    active=0
    for p in "${owned[@]}"; do kill -0 "$p" 2>/dev/null && active=1; done
    [[ $active == 0 ]] && break
    sleep .2
  done
  if [[ -n ${joint:-} ]]; then kill -TERM -- "-$joint" 2>/dev/null || true; fi
  for p in "${owned[@]}"; do kill -TERM "$p" 2>/dev/null || true; wait "$p" 2>/dev/null || true; done
  release_pointer
}
trap cleanup EXIT
trap 'date -u +%FT%TZ > "$run/interrupted"; exit 130' INT TERM HUP
active_tmp=$(mktemp "$base/.active.XXXXXXXX")
printf '%s\t%s\t%s\n' "$$" "$start_ticks" "$run" >"$active_tmp"
mv -f -- "$active_tmp" "$active_file"
ulimit -c 0
mkdir -p Log/result roslog
export ROS_LOG_DIR="$run/roslog" ROS_HOME="$run/roshome"
elf=${R3_FRONTEND_ELF:-"$frontend/install/fast_livo/lib/fast_livo/fastlivo_mapping"}
elf_sha=${R3_FRONTEND_SHA:-9e9fc891dcef46c6859e215467fb1ad9620a7f215a6991e60e9b9eef22fe0bcd}
adapter="$r3_ws/install/culvert_livo_adapter/lib/culvert_livo_adapter/culvert_livo_adapter_node"
adapter_yaml="$r3_ws/install/culvert_livo_adapter/share/culvert_livo_adapter/config/isolated_test.yaml"
cp "$adapter_yaml" "$run/adapter.yaml"
cp "$live_config" "$run/original_live_parameters.yaml"
python3 - <<'PY'
from pathlib import Path
import yaml
p=yaml.safe_load(Path("original_live_parameters.yaml").read_bytes())
p['/**']['ros__parameters']['use_sim_time']=True
Path('resolved.yaml').write_text(yaml.safe_dump(p,sort_keys=False))
PY
echo "$elf_sha  $elf" | sha256sum -c - >frontend_identity.txt
sha256sum "$elf" "$adapter" "$adapter_yaml" "$live_config" "$run/resolved.yaml" "$monitor" \
  "$ws/scripts/play_measurement_clock.py" "$tools_dir"/{frontend_replay.sh,frontend_report.py,freeze_scans.py,freeze_verify.py} \
  "$bag/metadata.yaml" "$bag/slice.json" >sha256.txt
if [[ -n $extra ]]; then sha256sum "$extra" >>sha256.txt; fi
ldd "$elf" >frontend_ldd.txt
ldd "$adapter" >adapter_ldd.txt
if grep -q 'not found' frontend_ldd.txt adapter_ldd.txt; then exit 1; fi
python3 - <<'PY'
import json,os,platform,rclpy,time
rclpy.init()
n=rclpy.create_node('r3_empty_graph_preflight')
time.sleep(1.8)
names=n.get_node_names()
open("runtime_identity.json","w").write(json.dumps(dict(start_utc_epoch=time.time(), machine=platform.machine(),
    domain=os.environ["ROS_DOMAIN_ID"],localhost=os.environ["ROS_LOCALHOST_ONLY"], empty_graph_nodes=names,
    freeze_after_s=os.getenv("R3_FREEZE_FROM_S","0"),rate=os.getenv("R3_RATE","1")),indent=2))
assert set(names)=={n.get_name()}, names
n.destroy_node();rclpy.shutdown()
PY
python3 -u "$tools_dir/freeze_scans.py" "$run" "$run/adapter.yaml" >capture.log 2>&1 & capture=$!; owned+=("$capture")
for i in {1..100}; do [[ -f capture.ready ]] && break; kill -0 "$capture"; sleep .2; done
test -f capture.ready
"$adapter" --ros-args --params-file "$run/adapter.yaml" -p use_sim_time:=true >adapter.log 2>&1 & ad=$!; owned+=("$ad")
extra_args=()
if [[ -n $extra ]]; then
  setsid "$extra" >joint_node.log 2>&1 & joint=$!; owned+=("$joint"); extra_args+=("localizer=$joint")
fi
taskset -c 4-7 nice -n 5 "$elf" --ros-args --disable-external-lib-logs --params-file "$run/resolved.yaml" >algorithm.log 2>&1 & mapper=$!; owned+=("$mapper")
python3 -u "$monitor" "mapper=$mapper" "adapter=$ad" "capture=$capture" "${extra_args[@]}" >system.jsonl & mon=$!; owned+=("$mon")
python3 "$frontend/runtime/ros_input.py" parameters "$run" >parameters.log 2>&1
if [[ -n ${R3_EXTRA_READY_FILE:-} ]]; then
  test -n "$extra" && [[ $R3_EXTRA_READY_FILE != */* ]]
  for i in {1..300}; do [[ -e $R3_EXTRA_READY_FILE ]] && break; kill -0 "$joint"; sleep .2; done
  test -e "$R3_EXTRA_READY_FILE"
fi
sleep 1
date -u +%s.%N >playback_start_wall.txt
python3 -u "$ws/scripts/play_measurement_clock.py" "$run" --bag "$bag" --rate "${R3_RATE:-1}" >playback.log 2>&1 & player=$!; owned+=("$player")
while kill -0 "$player" 2>/dev/null; do
  kill -0 "$mapper"; kill -0 "$ad"; kill -0 "$capture"
  if [[ -n $extra ]]; then kill -0 "$joint"; fi
  sleep .4
done
wait "$player"
date -u +%s.%N >playback_end_wall.txt
sleep 3
kill -INT "$capture"; cap_ok=1; wait "$capture" || cap_ok=0
kill -INT "$mapper"; wait "$mapper"
kill -INT "$ad"; wait "$ad"
if [[ -n $extra ]]; then kill -INT "$joint"; wait "$joint" || test "$?" = 130; fi
wait "$mon"
python3 "$tools_dir/frontend_report.py" "$run"
python3 "$tools_dir/freeze_verify.py" "$run" --write
test "$cap_ok" = 1
touch completed
release_pointer
trap - EXIT
