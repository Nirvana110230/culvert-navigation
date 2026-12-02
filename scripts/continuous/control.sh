#!/usr/bin/env bash
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$here/env.sh"
command="${1:-}"
case "$command" in
  start|foreground)
    [[ $# -ge 4 && $# -le 5 ]] || { echo "usage: $0 $command replay|live PARAMS GRAVITY_RECORD_OR_FRONTEND_RUN [true|false]" >&2; exit 2; }
    mode="$2"
    [[ "$mode" == replay || "$mode" == live ]] || exit 2
    default_domain=223
    if [[ "$mode" == live ]]; then default_domain=215; fi
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-$default_domain}"
    params="$(realpath -e -- "$3")"
    input="$(realpath -e -- "$4")"
    nav2="${5:-false}"
    [[ "$nav2" == true || "$nav2" == false ]] || exit 2
    root="${CULVERT_SESSION_DIR:-}"
    if [[ -z "$root" ]]; then root="$(mktemp -d "$CULVERT_CONTINUOUS_WS/session-XXXXXXXX")"; fi
    if [[ "$command" == start ]]; then
      printf 'Session log directory: %s\n' "$root"
      exec systemd-run --user --collect --unit="culvert-continuous-$ROS_DOMAIN_ID" \
        --property=KillMode=control-group --property=TimeoutStopSec=12 \
        --property="StandardOutput=append:$root/console.log" --property=StandardError=inherit \
        --setenv="CULVERT_SESSION_DIR=$root" \
        --setenv="CULVERT_CONTINUOUS_WS=$CULVERT_CONTINUOUS_WS" \
        --setenv="ROS_DOMAIN_ID=$ROS_DOMAIN_ID" --setenv="ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY" \
        --setenv="RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION" \
        --setenv="CULVERT_FIELD_ROOT=${CULVERT_FIELD_ROOT:-$(dirname "$CULVERT_CONTINUOUS_WS")/p1_r34_field_20261201}" \
        /bin/bash "$here/control.sh" foreground "$mode" "$params" "$input" "$nav2"
    fi
    python3 "$here/session_params.py" "$mode" "$input" "$root/session.yaml"
    export ROS_LOG_DIR="$root/roslog"
    children=()
    cleanup() {
      if (( ${#children[@]} )); then
        kill -INT "${children[@]}" 2>/dev/null || true
        for pid in "${children[@]}"; do wait "$pid" 2>/dev/null || true; done
      fi
    }
    trap cleanup EXIT
    trap 'exit 130' INT TERM
    if [[ "$mode" == live ]]; then
      field="${CULVERT_FIELD_ROOT:-$(dirname "$CULVERT_CONTINUOUS_WS")/p1_r34_field_20261201}"
      [[ "$(git -C "$field" rev-parse HEAD)" == f5327764b36e9d350f1208792dcf91078b169191 ]]
      python3 "$here/measurement_clock.py" "$field" &
      children+=("$!")
    fi
    ros2 launch culvert_livo_adapter continuous.launch.py "params_file:=$params" \
      "session_file:=$root/session.yaml" "nav2:=$nav2" &
    children+=("$!")
    wait -n "${children[@]}"
    ;;
  status|stop)
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-223}"
    unit="culvert-continuous-$ROS_DOMAIN_ID.service"
    if [[ "$command" == stop ]]; then
      systemctl --user stop "$unit"
      systemctl --user show "$unit" -p ActiveState -p SubState
    else
      systemctl --user show "$unit" -p ActiveState -p SubState -p MainPID
      timeout 6 ros2 topic echo --no-daemon /culvert/localization/status --once
    fi
    ;;
  *) echo "usage: $0 {start|status|stop} (set ROS_DOMAIN_ID for the session)" >&2; exit 2 ;;
esac
