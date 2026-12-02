#!/usr/bin/env bash
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$here/env.sh"
domain="${1:-$ROS_DOMAIN_ID}"
[[ "$domain" =~ ^[0-9]{1,3}$ ]] || exit 2
unit="culvert-route-$domain.service"
systemctl --user show "$unit" -p ActiveState -p SubState -p MainPID -p ExecMainStatus
last="$CULVERT_ROUTE_WS/last-run-$domain"
if [[ -f "$last" ]]; then
  dir="$(cat "$last")"
  printf '%s\n' "$dir"
  if [[ -f "$dir/exit-status" ]]; then printf 'exit='; cat "$dir/exit-status"; fi
  if [[ -f "$dir/console.log" ]]; then tail -15 "$dir/console.log"; fi
fi
