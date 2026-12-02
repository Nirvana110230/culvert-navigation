#!/usr/bin/env bash
export CULVERT_ROUTE_WS="${CULVERT_ROUTE_WS:-$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)}"
export CULVERT_CONTINUOUS_WS="${CULVERT_CONTINUOUS_WS:-$CULVERT_ROUTE_WS/../continuous_20261202}"
source "$CULVERT_CONTINUOUS_WS/scripts/continuous/env.sh"
source "$CULVERT_ROUTE_WS/install/local_setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-231}"
