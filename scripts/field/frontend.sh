#!/usr/bin/env bash
# Board-side foreground entry. The supervisor owns the lifetime of this process.
set -eo pipefail
here=$(cd -- "$(dirname -- "$0")" && pwd -P)
if [[ $# != 2 ]]; then echo "usage: frontend.sh {software|preflight|run|status|verify} RUN" >&2; exit 2; fi
export PYTHONDONTWRITEBYTECODE=1
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /data/robot/livo_pgo_dev/candidate_z_20261128/env.sh
export OMP_MAX_ACTIVE_LEVELS=1 OMP_DYNAMIC=FALSE MALLOC_ARENA_MAX=2
unset FAST_LIVO2_OFFLINE_BAG STUDY_MUTE_VISION STUDY_PREFIX_SECONDS STUDY_GEOMETRY_ONLY
unset FAST_LIVO_KF_INTERVAL_S FAST_LIVO_KF_DISTANCE_M FAST_LIVO_KF_ANGLE_DEG LIVO_PROBE_FIXED_EXPOSURE_US
exec /usr/bin/python3 -u "$here/frontend.py" "$1" "$2"
