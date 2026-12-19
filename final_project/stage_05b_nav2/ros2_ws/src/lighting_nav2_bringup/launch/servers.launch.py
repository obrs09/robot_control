from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = str(Path(get_package_share_directory('lighting_nav2_bringup'))/'config/nav2.yaml')
    return LaunchDescription([
        Node(package='nav2_planner', executable='planner_server', parameters=[config], output='screen'),
        Node(package='nav2_controller', executable='controller_server', parameters=[config],
             remappings=[('cmd_vel', '/nav2/cmd_vel')], output='screen'),
        Node(package='nav2_behaviors', executable='behavior_server', parameters=[config],
             remappings=[('cmd_vel', '/nav2/turn_cmd_vel')], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
             parameters=[{'use_sim_time': True, 'autostart': True,
                 'node_names': ['planner_server', 'controller_server', 'behavior_server'], 'bond_timeout': 6.0}], output='screen'),
    ])
