from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('culvert_livo_adapter'))
    manager = Node(
        package='culvert_livo_adapter', executable='culvert_continuous_localization_node',
        parameters=[LaunchConfiguration('params_file'), LaunchConfiguration('session_file'),
                    {'use_sim_time': True}], output='screen',
    )
    smoke = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(share / 'launch/nav2_smoke.launch.py')),
        condition=IfCondition(LaunchConfiguration('nav2')),
    )
    return LaunchDescription([
        DeclareLaunchArgument('params_file'),
        DeclareLaunchArgument('session_file'),
        DeclareLaunchArgument('nav2', default_value='false'),
        RegisterEventHandler(OnProcessExit(target_action=manager, on_exit=[Shutdown()])),
        manager,
        smoke,
    ])
