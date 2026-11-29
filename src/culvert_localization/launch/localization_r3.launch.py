from os.path import join

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = join(get_package_share_directory('culvert_localization'), 'config', 'r3.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=config),
        Node(package='culvert_localization', executable='localizer_r3', name='culvert_localization_r3',
             output='screen', parameters=[LaunchConfiguration('config')]),
    ])
