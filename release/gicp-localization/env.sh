# Source only from the release entry. The field process retains its existing independent environment.
workspace=/home/orangepi/culvert_navigation_ws
field="$workspace/p1_r34_field_20261201/scripts/field"
c11="$workspace/c11_standalone_20261203"
continuous="$c11/scripts/continuous"
route="$workspace/route_20261202"
route_scripts="$route/scripts/route_navigation"
nav_base="$workspace/continuous_20261202/nav2"
nav_overlay="$nav_base/opt/ros/humble"
data=/data/robot
field_runs="$data/maps/fast_livo2/field_r34"
sessions="$data/navigation_dev/gicp_localization_v1/sessions"
history="$field_runs/corridor05_20261201T105053Z_q3_isrlq"
unit=culvert-gicp-localization-v1.service
export workspace field c11 continuous route route_scripts field_runs
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS2CLI_NO_DAEMON=1

ros_env() {
  unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_NAMESPACE
  source /data/robot/livo_pgo_dev/candidate_z_20261128/env.sh
  source "$c11/install/local_setup.bash"
  export ROS_DOMAIN_ID="$1"
}
nav_env() {
  source "$route/install/local_setup.bash"
  export AMENT_PREFIX_PATH="$nav_overlay:$AMENT_PREFIX_PATH"
  export LD_LIBRARY_PATH="$nav_overlay/lib:$nav_base/usr/lib:$LD_LIBRARY_PATH"
  export PYTHONPATH="$nav_overlay/local/lib/python3.10/dist-packages:${PYTHONPATH:-}"
}
