"""Launch the inherited Humble Nav2 packages with the route profile."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    directory = Path(__file__).resolve().parent
    use_sim_time = LaunchConfiguration("use_sim_time")
    params = RewrittenYaml(
        source_file=LaunchConfiguration("params_file"),
        param_rewrites={
            "use_sim_time": use_sim_time,
            "yaml_filename": LaunchConfiguration("map"),
            "local_costmap.local_costmap.ros__parameters.obstacle_layer.lidar.topic":
                LaunchConfiguration("cloud_topic"),
        },
        convert_types=True,
    )
    return LaunchDescription([
        DeclareLaunchArgument("map", description="Absolute Nav2 Map Server YAML path"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("params_file", default_value=str(directory / "nav2.yaml")),
        DeclareLaunchArgument("cloud_topic", default_value="/culvert/navigation/obstacles"),
        Node(
            package="nav2_map_server", executable="map_server",
            name="map_server", output="screen", parameters=[params],
        ),
        Node(
            package="nav2_controller", executable="controller_server",
            name="controller_server", output="screen", parameters=[params],
            remappings=[("cmd_vel", "/culvert_test/nav2/cmd_vel")],
        ),
        Node(
            package="nav2_lifecycle_manager", executable="lifecycle_manager",
            name="lifecycle_manager_culvert_route", output="screen",
            parameters=[{
                "autostart": True,
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "node_names": ["map_server", "controller_server"],
            }],
        ),
    ])
