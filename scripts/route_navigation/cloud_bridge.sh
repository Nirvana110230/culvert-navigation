#!/usr/bin/env bash
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
domain="${ROS_DOMAIN_ID:-215}"
source /data/robot/livo_pgo_dev/candidate_z_20261128/env.sh
export ROS_DOMAIN_ID="$domain"
exec python3 -u "$here/livox_obstacles.py"
