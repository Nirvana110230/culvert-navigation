#!/usr/bin/env bash
set -eo pipefail
field=$(cd "$(dirname "$0")" && pwd -P)
root=/data/robot/livo_pgo_dev/candidate_z_20261128
if [[ -z ${DISPLAY:-} && -S /tmp/.X11-unix/X1 ]]; then export DISPLAY=:1; fi
export XAUTHORITY=${XAUTHORITY:-"$HOME/.Xauthority"}
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
case "${1:-}" in
  --map)
    shift
    run=$(realpath -e -- "${1:-/data/robot/maps/fast_livo2/field_r34/latest}")
    source /opt/ros/humble/setup.bash
    export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=215 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export FASTRTPS_DEFAULT_PROFILES_FILE="$root/configs/sensors/fastdds_camera.xml"
    export QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2
    echo "P1 本轮建图 · 域 215 · $run"
    exec rviz2 -d "$root/runtime/continuous.rviz" --ros-args -r __node:=r34_field_mapping_view \
      -r /tf:=/r34_frontend_archive/tf -r /tf_static:=/r34_frontend_archive/tf_static
    ;;
esac
exec python3 "$field/view.py" "$@"
