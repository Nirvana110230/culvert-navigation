#!/usr/bin/env bash
set -eo pipefail
field=$(cd "$(dirname "$0")" && pwd -P)
root=$(cd "$field/../.." && pwd -P)
mode=start
case "${1:-}" in
  prepare|--preflight) mode=prepare; shift ;;
  observe|resources) mode=$1; shift ;;
esac
target=${1:?用法 localize.sh [prepare|observe|resources] RUN [MAPPER_PID LOCALIZER_PID]}
if [[ $mode == prepare ]]; then mkdir -p -- "$target"; fi
run=$(realpath -e -- "$target")
shift
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=4 OMP_MAX_ACTIVE_LEVELS=1 OMP_DYNAMIC=FALSE
export PYTHONPATH="$root/src/culvert_localization/scripts:/data/robot/livo_pgo_dev/backend_dev/pydeps:${PYTHONPATH:-}"
if [[ $mode == resources ]]; then
  mapper=${1:?MAPPER_PID}; localizer=${2:?LOCALIZER_PID}; shift 2
  [[ $mapper =~ ^[1-9][0-9]*$ && $localizer =~ ^[1-9][0-9]*$ && -d /proc/$mapper && -d /proc/$localizer ]]
  set -C
  exec taskset -c 0-3 nice -n 10 python3 "$root/scripts/r2/monitor.py" mapper="$mapper" localizer="$localizer" "$@" >"$run/system.jsonl"
fi
if [[ $mode == start || $mode == prepare ]]; then
  python3 "$field/localize_config.py" "$run"
  if [[ $mode == prepare ]]; then exit 0; fi
  [[ ! -e "$run/localizer.ready" && ! -e "$run/localization.jsonl" ]]
fi
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-215} ROS_LOCALHOST_ONLY=1 ROS2CLI_NO_DAEMON=1
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE=${FASTRTPS_DEFAULT_PROFILES_FILE:-/data/robot/livo_pgo_dev/candidate_z_20261128/configs/sensors/fastdds_camera.xml}
export ROS_LOG_DIR="$run/roslog"
mkdir -p -- "$ROS_LOG_DIR"
if [[ $mode == observe ]]; then
  exec taskset -c 0-3 nice -n 5 python3 "$field/status_metrics.py" --observe "$run"
fi
cd "$run"
exec taskset -c 2-7 python3 "$field/localize_live.py" --ros-args --params-file "$run/localizer.yaml"
