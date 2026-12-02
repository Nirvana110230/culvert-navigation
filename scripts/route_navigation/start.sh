#!/usr/bin/env bash
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$here/env.sh"
mode="${1:-}"; scenario="${2:-}"
if [[ $# -lt 2 ]]; then
  echo "usage: $0 {simulation SCENARIO|history {r4,r5-opening,r5-gap}|dry-run real} [--map YAML] [--route JSON] [--domain N] [--cloud TOPIC] [--p1-session DIR] [--timeout SECONDS] [--manual]" >&2
  exit 2
fi
shift 2
map= route= out= p1= timeout=85 manual=false
cloud=/culvert/navigation/obstacles
while [[ $# -gt 0 ]]; do
  if [[ "$1" == --manual ]]; then manual=true; shift; continue; fi
  [[ $# -ge 2 ]] || exit 2
  case "$1" in
    --map) map="$2";; --route) route="$2";; --domain) ROS_DOMAIN_ID="$2";;
    --cloud) cloud="$2";; --p1-session) p1="$(realpath -e "$2")";;
    --timeout) timeout="$2";; --runs) out="$2";;
    *) echo "unknown option: $1" >&2; exit 2;;
  esac
  shift 2
done
[[ "$ROS_DOMAIN_ID" =~ ^[0-9]{1,3}$ && "$timeout" =~ ^[0-9]{1,3}$ ]] || exit 2
(( 10#$ROS_DOMAIN_ID <= 232 && 10#$timeout > 0 )) || exit 2
export ROS_DOMAIN_ID
case "$mode/$scenario" in
  simulation/straight|simulation/obstacle|simulation/gap|simulation/faults|history/r4|history/r5-opening|history/r5-gap)
    fixture="$here/nav2/fixtures/straight";;
  simulation/curve) fixture="$here/nav2/fixtures/curve";;
  simulation/branch|simulation/obstacle-rear) fixture="$here/nav2/fixtures/branch";;
  simulation/real|dry-run/real) fixture="$CULVERT_ROUTE_WS/assets/r3";;
  *) echo "unknown mode or scenario: $mode/$scenario" >&2; exit 2;;
esac
if [[ "$mode" == simulation && "$cloud" != /culvert/navigation/obstacles ]]; then
  echo "simulation publishes its isolated standard obstacle topic" >&2
  exit 2
fi
if [[ "$mode" == simulation && "$ROS_DOMAIN_ID" == 215 ]]; then
  echo "select an isolated simulation domain" >&2
  exit 2
fi
default_yaml="$fixture/map.yaml"
if [[ "$scenario" == real ]]; then default_yaml="$fixture/corridor.yaml"; fi
map="$(realpath -e "${map:-$default_yaml}")"
route="$(realpath -e "${route:-$fixture/route.json}")"
unit="culvert-route-$ROS_DOMAIN_ID.service"
if systemctl --user is-active --quiet "$unit"; then
  echo "already running: $unit" >&2
  exit 1
fi
systemctl --user reset-failed "$unit" 2>/dev/null || true
options=()
if [[ "$mode" != dry-run || -n "$p1" ]]; then options+=(--new-localizer); fi
python3 "$here/graph_preflight.py" "${options[@]}" >&2
out="${out:-$CULVERT_ROUTE_WS/runs}"
mkdir -p -- "$out"
dir="$(mktemp -d "$(realpath -e "$out")/$mode-$scenario-XXXXXXXX")"
printf 'mode=%s\nscenario=%s\nros_domain=%s\nmap=%s\nroute=%s\ncloud=%s\nboard_started=%s\n' \
  "$mode" "$scenario" "$ROS_DOMAIN_ID" "$map" "$route" "$cloud" "$(date -Ins)" > "$dir/session.txt"
{
  sha256sum "$map" "$route"
  image="$(python3 -c 'import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))["image"])' "$map")"
  if [[ "$image" != /* ]]; then image="$(dirname "$map")/$image"; fi
  sha256sum "$image"
} > "$dir/input-sha256.txt"
systemd-run --user --quiet --collect --unit="$unit" --property=KillMode=control-group \
  --property=TimeoutStopSec=12s --property="RuntimeMaxSec=$((10#$timeout + 75))" \
  --working-directory="$CULVERT_ROUTE_WS" --setenv="ROS_DOMAIN_ID=$ROS_DOMAIN_ID" \
  --setenv="CULVERT_ROUTE_WS=$CULVERT_ROUTE_WS" --setenv="CULVERT_CONTINUOUS_WS=$CULVERT_CONTINUOUS_WS" \
  bash "$here/run.sh" "$mode" "$scenario" "$dir" "$map" "$route" "$cloud" "$p1" "$timeout" "$manual"
printf '%s\n' "$dir" > "$CULVERT_ROUTE_WS/last-run-$ROS_DOMAIN_ID"
printf '%s\n' "$dir"
