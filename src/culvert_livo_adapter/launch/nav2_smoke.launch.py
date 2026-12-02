from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory('culvert_livo_adapter')) / 'config'
    params = str(config / 'nav2_smoke.yaml')
    return LaunchDescription([
        Node(package='nav2_controller', executable='controller_server',
             parameters=[params], output='screen',
             remappings=[('cmd_vel', '/culvert_test/nav2/cmd_vel')]),
        Node(package='nav2_map_server', executable='map_server',
             parameters=[params, {'yaml_filename': str(config / 'nav2_smoke_map.yaml')}],
             output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_culvert_smoke', output='screen',
             parameters=[{'use_sim_time': True, 'autostart': True,
                          'node_names': ['map_server', 'controller_server']}]),
    ])
