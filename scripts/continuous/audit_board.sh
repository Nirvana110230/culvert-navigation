#!/usr/bin/env bash
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$here/env.sh"
[[ $# -ge 3 ]] || { echo "usage: $0 OUT GRAVITY NAV2 [replay_audit.py options]" >&2; exit 2; }
out="$(realpath -m -- "$1")"
gravity="$(realpath -e -- "$2")"
nav2="$3"
shift 3
mkdir -- "$out"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-223}"
unit="culvert-continuous-$ROS_DOMAIN_ID.service"
param="$CULVERT_CONTINUOUS_WS/src/culvert_livo_adapter/config/continuous_replay.yaml"
started=false
monitor=
cleanup() {
  if [[ -n "$monitor" ]]; then kill "$monitor" 2>/dev/null || true; wait "$monitor" 2>/dev/null || true; fi
  if [[ "$started" == true ]]; then
    systemctl --user stop "$unit"
    systemctl --user show "$unit" -p ActiveState -p SubState > "$out/stopped.txt"
  fi
}
trap cleanup EXIT
trap 'exit 130' INT TERM
export CULVERT_SESSION_DIR="$out"
bash "$here/control.sh" start replay "$param" "$gravity" "$nav2"
started=true
group="$(systemctl --user show "$unit" -p ControlGroup --value)"
cgroup="/sys/fs/cgroup$group/cgroup.procs"
[[ "$group" == *"/$unit" ]]
for _ in {1..60}; do
  procs=()
  if [[ -f "$cgroup" ]]; then
    while read -r pid; do
      exe="$(readlink "/proc/$pid/exe" || true)"
      case "${exe##*/}" in
        culvert_continuous_localization_node|controller_server|map_server|lifecycle_manager)
          procs+=("${exe##*/}=$pid") ;;
      esac
    done < "$cgroup"
  fi
  expected=1
  if [[ "$nav2" == true ]]; then expected=4; fi
  if (( ${#procs[@]} == expected )); then break; fi
  sleep .2
done
(( ${#procs[@]} == expected ))
python3 "$here/resources.py" "$out/resources.csv" --seconds 150 "${procs[@]}" &
monitor="$!"
extra=()
if [[ "$nav2" == true ]]; then extra+=(--nav2); fi
python3 "$here/replay_audit.py" "$out/results" "${extra[@]}" "$@" | tee "$out/audit.log"
