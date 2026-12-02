#!/usr/bin/env bash
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$here/env.sh"
case "${1:-route}" in
  route) topic=/culvert/navigation/route_state; type=std_msgs/msg/String;;
  gate) topic=/culvert/navigation/gate_state; type=std_msgs/msg/String;;
  localization) topic=/culvert/localization/status; type=culvert_livo_adapter/msg/LocalizationStatus;;
  speed) topic=/culvert_test/nav2/cmd_vel; type=geometry_msgs/msg/Twist;;
  graph) exec ros2 topic list -t;;
  rviz) exec ros2 run rviz2 rviz2 -d "$here/route.rviz";;
  *) echo "usage: $0 {route|gate|localization|speed|graph|rviz}" >&2; exit 2;;
esac
exec ros2 topic echo "$topic" "$type"
