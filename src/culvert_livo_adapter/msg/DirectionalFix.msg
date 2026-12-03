# Header stamp, full anchor stamp and valid_until share the P1 measurement clock.
std_msgs/Header header
geometry_msgs/Pose lidar_pose
geometry_msgs/Vector3 weak_axis_map
builtin_interfaces/Time full_anchor_stamp
builtin_interfaces/Time valid_until
float64 longitudinal_uncertainty_m
