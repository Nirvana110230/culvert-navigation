#!/usr/bin/env bash
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$here/env.sh"
domain="${1:-$ROS_DOMAIN_ID}"
[[ "$domain" =~ ^[0-9]{1,3}$ ]] || exit 2
unit="culvert-route-$domain.service"
if systemctl --user is-active --quiet "$unit"; then systemctl --user stop "$unit"; fi
systemctl --user show "$unit" -p ActiveState -p SubState -p MainPID
! systemctl --user is-active --quiet "$unit"
