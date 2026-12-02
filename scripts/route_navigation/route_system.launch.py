"""Board launch for fixed route navigation, with exactly one optional localization owner."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    directory = Path(__file__).resolve().parent
    config = LaunchConfiguration
    use_clock = ParameterValue(config("use_sim_time"), value_type=bool)
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(directory / "nav2/nav2.launch.py")),
        launch_arguments={"map": config("map"), "use_sim_time": config("use_sim_time"),
                          "cloud_topic": config("cloud_topic")}.items(),
    )
    localization = Node(
        package="culvert_livo_adapter", executable="culvert_continuous_localization_node",
        output="screen", condition=IfCondition(config("with_localization")),
        parameters=[config("localization_params"), config("session_params"), {"use_sim_time": use_clock}],
    )
    gate = Node(
        package="culvert_route_control", executable="route_motion_gate", output="screen",
        parameters=[{"mode": config("mode"), "cloud_topic": config("cloud_topic"),
                     "use_sim_time": use_clock}],
    )
    manager = ExecuteProcess(
        cmd=["python3", "-u", str(directory / "route_manager.py"), "--route", config("route"),
             "--mode", config("mode"), "--ros-args", "-p", ["use_sim_time:=", config("use_sim_time")]],
        output="screen",
    )
    return LaunchDescription([
        DeclareLaunchArgument("map"), DeclareLaunchArgument("route"),
        DeclareLaunchArgument("mode", default_value="dry-run"),
        DeclareLaunchArgument("with_localization", default_value="false"),
        DeclareLaunchArgument("localization_params", default_value=""),
        DeclareLaunchArgument("session_params", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("cloud_topic", default_value="/culvert/navigation/obstacles"),
        *[RegisterEventHandler(OnProcessExit(target_action=node, on_exit=[Shutdown()]))
          for node in (localization, gate, manager)],
        localization, nav2, gate, manager,
    ])
