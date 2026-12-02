#!/usr/bin/env bash
# Source from the new board workspace or define CULVERT_CONTINUOUS_WS.
export CULVERT_CONTINUOUS_WS="${CULVERT_CONTINUOUS_WS:-$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)}"
source /opt/ros/humble/setup.bash
source "$CULVERT_CONTINUOUS_WS/install/local_setup.bash"
overlay="$CULVERT_CONTINUOUS_WS/nav2/opt/ros/humble"
if [[ -d "$overlay" ]]; then
  export AMENT_PREFIX_PATH="$overlay${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
  export LD_LIBRARY_PATH="$overlay/lib:$CULVERT_CONTINUOUS_WS/nav2/usr/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  export PYTHONPATH="$overlay/local/lib/python3.10/dist-packages${PYTHONPATH:+:$PYTHONPATH}"
fi
unset overlay
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
