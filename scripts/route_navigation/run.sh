#!/usr/bin/env bash
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$here/env.sh"
mode="$1"; scenario="$2"; dir="$3"; map="$4"; route="$5"; cloud="$6"; p1="$7"; timeout="$8"; manual="$9"
exec >> "$dir/console.log" 2>&1
children=()
finish() {
  rc=$?
  trap - EXIT
  if [[ -n "${launch_pid:-}" ]]; then kill -INT "$launch_pid" 2>/dev/null || true; fi
  for pid in "${children[@]}"; do
    if [[ "$pid" != "${launch_pid:-}" ]]; then kill -TERM "$pid" 2>/dev/null || true; fi
  done
  for pid in "${children[@]}"; do wait "$pid" 2>/dev/null || true; done
  printf '%s\n' "$rc" > "$dir/exit-status"
  exit "$rc"
}
trap finish EXIT
trap 'exit 143' TERM INT
base="$CULVERT_CONTINUOUS_WS/src/culvert_livo_adapter/config/continuous_replay.yaml"
continuous="$CULVERT_CONTINUOUS_WS/scripts/continuous"
localization=true
params_args=()
case "$mode/$scenario" in
  simulation/*) gravity="$CULVERT_CONTINUOUS_WS/verification/synthetic-gravity.json";;
  history/r4)
    gravity="$CULVERT_CONTINUOUS_WS/verification/r4-gravity.json"
    source_run=/data/robot/navigation_dev/r3_20261129/runs/r34_p1_final_full_cLvijrga
    poses="$source_run/source_states.csv"; duration=28; selection=opening;;
  history/r5-*)
    source_run=/data/robot/maps/fast_livo2/field_r34/corridor05_20261201T105053Z_q3_isrlq
    gravity="$source_run/frontend/gravity_transform.json"
    poses="$source_run/frontend/keyframes/states.csv"; duration=22; selection="${scenario#r5-}";;
  dry-run/*)
    localization=false
    if [[ -n "$p1" ]]; then
      localization=true
      field="$(dirname "$CULVERT_CONTINUOUS_WS")/p1_r34_field_20261201"
      [[ "$(git -C "$field" rev-parse HEAD)" == f5327764b36e9d350f1208792dcf91078b169191 ]]
      python3 "$continuous/session_params.py" live "$p1" "$dir/gravity.yaml"
      sed 's/profile: replay/profile: live_test/' "$base" > "$dir/localization.yaml"
      base="$dir/localization.yaml"
      python3 "$continuous/measurement_clock.py" "$field" &
      children+=("$!")
    fi;;
esac
export ROS_LOG_DIR="$dir/roslog"
if [[ "$mode" != dry-run ]]; then
  python3 "$continuous/session_params.py" replay "$gravity" "$dir/gravity.yaml"
fi
if [[ "$localization" == true ]]; then
  params_args+=("localization_params:=$base" "session_params:=$dir/gravity.yaml")
fi

env --default-signal=INT,TERM ros2 launch "$here/route_system.launch.py" "mode:=$mode" "map:=$map" "route:=$route" \
  "with_localization:=$localization" "cloud_topic:=$cloud" "${params_args[@]}" &
launch_pid="$!"
children+=("$launch_pid")

case "$mode" in
  simulation)
    options=()
    if [[ "$manual" == true ]]; then options+=(--manual); fi
    python3 "$here/simulate.py" --route "$route" --map "$map" --output "$dir" --scenario "$scenario" \
      --extrinsics "$base" --timeout "$timeout" "${options[@]}" &
    driver_pid="$!"
    children+=("$driver_pid");;
  history)
    python3 "$here/history_capture.py" "$dir" &
    children+=("$!")
    python3 "$continuous/replay_audit.py" "$dir/history" --poses "$poses" \
      --fixes "$source_run/localization.jsonl" --select "$selection" --seconds "$duration" &
    driver_pid="$!"
    children+=("$driver_pid");;
  dry-run) driver_pid="$launch_pid";;
esac
group="$(awk -F: '$1==0 {print $3}' /proc/self/cgroup)"
[[ "$group" == *"/culvert-route-$ROS_DOMAIN_ID.service" ]]
registry="/sys/fs/cgroup$group/cgroup.procs"
for _ in {1..60}; do
  processes=()
  : > "$dir/pids.new"
  while read -r pid; do
    exe="$(readlink "/proc/$pid/exe" || true)"
    name="${exe##*/}"
    if [[ "$name" == python3.10 || "$name" == python3 ]]; then
      args="$(tr '\000' '\n' < "/proc/$pid/cmdline" 2>/dev/null || true)"
      case "$args" in
        *route_manager.py*) name=route_manager;;
        *simulate.py*) name=virtual_chassis;;
        *replay_audit.py*) name=history_driver;;
      esac
    fi
    case "$name" in
      culvert_continuous_localization_node|controller_server|map_server|lifecycle_manager|route_motion_gate|route_manager|virtual_chassis|history_driver)
        printf '%s %s\n' "$pid" "$name" >> "$dir/pids.new"
        processes+=("$name=$pid");;
    esac
  done < "$registry"
  mv -f "$dir/pids.new" "$dir/pids"
  expected=7
  if [[ "$mode" == dry-run ]]; then
    expected=5
    if [[ "$localization" == true ]]; then expected=6; fi
  fi
  if (( ${#processes[@]} >= expected )); then break; fi
  kill -0 "$launch_pid" 2>/dev/null || exit 1
  sleep .2
done
if (( ${#processes[@]} < expected )); then
  echo "incomplete launch process set" >&2
  exit 1
fi
python3 "$continuous/resources.py" "$dir/resources.csv" --seconds "$((10#$timeout + 60))" "${processes[@]}" &
children+=("$!")
wait "$driver_pid"
