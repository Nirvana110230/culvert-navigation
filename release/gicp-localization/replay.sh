#!/usr/bin/env bash
# Called with one reserved offline domain and the production C1.1 install.
set -eo pipefail
mode=$1 out=$2 history=$3 here=$4
export ROS_LOG_DIR="$out/roslog"
[[ $ROS_DOMAIN_ID == 221 ]]
base="$c11/install/culvert_livo_adapter/lib/culvert_livo_adapter"
params="$c11/src/culvert_livo_adapter/config/continuous_replay.yaml"
children=()
cleanup() {
  local rc=$?
  trap - EXIT
  for pid in "${children[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
  for pid in "${children[@]}"; do wait "$pid" 2>/dev/null || true; done
  printf '%s\n' "$rc" > "$out/exit-status"
  exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT TERM

if [[ $mode == replay ]]; then
  gravity="$history/frontend/gravity_transform.json"
else
  gravity="$workspace/continuous_20261202/verification/synthetic-gravity.json"
fi
python3 "$continuous/session_params.py" replay "$gravity" "$out/gravity.yaml"
env --default-signal=INT,TERM "$base/culvert_continuous_localization_node" --ros-args \
  --params-file "$params" --params-file "$out/gravity.yaml" -p use_sim_time:=true \
  > "$out/c11.log" 2>&1 &
children+=("$!")

if [[ $mode == replay ]]; then
  # Existing audit verifies same-stamp TF geometry and permission; this is a historical flow.
  python3 "$continuous/replay_audit.py" "$out/observations" \
    --poses "$history/frontend/keyframes/states.csv" --fixes "$history/localization.jsonl" --seconds 24 \
    | tee "$out/replay-audit.json"
else
  fixture="$route_scripts/nav2/fixtures/straight"
  env --default-signal=INT,TERM ros2 launch "$route_scripts/route_system.launch.py" mode:=dry-run \
    with_localization:=false "map:=$fixture/map.yaml" "route:=$fixture/route.json" \
    >"$out/nav.log" 2>&1 &
  children+=("$!")
  env --default-signal=INT,TERM python3 "$route_scripts/simulate.py" --map "$fixture/map.yaml" \
    --route "$fixture/route.json" --scenario straight --initial-lateral 0 --initial-heading 0 \
    --extrinsics "$params" --output "$out/test-source" --manual > "$out/input.log" 2>&1 &
  children+=("$!")
  sleep 4
  python3 "$route_scripts/check_dry_run.py" "$out/dry-run-probe.json"
fi
