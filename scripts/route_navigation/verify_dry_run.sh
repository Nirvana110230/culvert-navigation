#!/usr/bin/env bash
# Offline dry-run plumbing test. The test source provides stationary P1 and correction inputs.
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
export ROS_DOMAIN_ID="${1:-228}"
source "$here/env.sh"
if [[ "$ROS_DOMAIN_ID" == 215 ]]; then exit 2; fi
fixture="$here/nav2/fixtures/straight"
out="$(bash "$here/start.sh" dry-run real --domain "$ROS_DOMAIN_ID" --map "$fixture/map.yaml" \
  --route "$fixture/route.json" --timeout 35)"
echo "$out"
children=()
finish() {
  rc=$?
  trap - EXIT
  for pid in "${children[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
  for pid in "${children[@]}"; do wait "$pid" 2>/dev/null || true; done
  bash "$here/stop.sh" "$ROS_DOMAIN_ID" | tee "$out/probe-stop.txt"
  exit "$rc"
}
trap finish EXIT
trap 'exit 143' TERM INT
base="$CULVERT_CONTINUOUS_WS/src/culvert_livo_adapter/config/continuous_replay.yaml"
base_bin="$CULVERT_CONTINUOUS_WS/install/culvert_livo_adapter/lib/culvert_livo_adapter"
python3 "$CULVERT_CONTINUOUS_WS/scripts/continuous/session_params.py" replay \
  "$CULVERT_CONTINUOUS_WS/verification/synthetic-gravity.json" "$out/test-gravity.yaml"
"$base_bin/culvert_continuous_localization_node" --ros-args --params-file "$base" \
  --params-file "$out/test-gravity.yaml" -p use_sim_time:=true > "$out/probe-localizer.log" 2>&1 &
children+=("$!")
python3 "$here/simulate.py" --map "$fixture/map.yaml" --route "$fixture/route.json" \
  --scenario straight --initial-lateral 0 --initial-heading 0 --extrinsics "$base" \
  --output "$out/test-source" --manual > "$out/probe-source.log" 2>&1 &
children+=("$!")
sleep 4
python3 "$here/check_dry_run.py" "$out/dry-run-probe.json" | tee "$out/probe-console.txt"
