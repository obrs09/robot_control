"""Tag-relative turn with wheel odometry and an online A-frame landmark map."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration as Arg
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from my_package.lab5_tag_navigation import TAG_IDS


def generate_launch_description():
    config = os.path.join(get_package_share_directory('my_package'), 'config')
    def typed(name, kind):
        return ParameterValue(Arg(name), value_type=kind)
    route = Node(package='my_package', executable='lab5_tag_turn', output='screen', parameters=[{
        'method': typed('method', str), 'target_tag': typed('target_tag', int),
        'turn_distance_m': typed('turn_distance_m', float),
        'after_turn_m': typed('after_turn_m', float), 'max_approach_m': typed('max_approach_m', float),
        'run_timeout_s': typed('run_timeout_s', float), 'allow_motion': typed('allow_motion', bool),
        'output_dir': typed('output_dir', str),
        'calibrations_file': os.path.join(config,'lab5_tag_turn_calibrations.yaml'),
    }])
    avoidance = Node(package='my_package', executable='obstacle_avoidance_light', name='obstacle_avoidance',
                     output='screen', parameters=[os.path.join(config,'lab5_avoidance_light.yaml')])
    mux = Node(package='my_package', executable='lab5_tag_turn_mux', name='tag_turn_mux', output='screen',
               parameters=[{'enable_motion': typed('allow_motion', bool),
                            'source_topics': ['/obstacle_avoidance/cmd_vel','/lab5/tag_turn/cmd_vel'],
                            'source_priorities': [100,10], 'source_timeouts_ms': [250,150],
                            'require_avoidance_heartbeat': True, 'max_forward_speed_m_s': .08,
                            'max_turn_speed_rad_s': .4}])
    return LaunchDescription([
        DeclareLaunchArgument('method', default_value='classic', choices=['classic','joint']),
        DeclareLaunchArgument('target_tag', default_value='1', choices=[str(tag) for tag in TAG_IDS],
                              description='ID of the tag that triggers the left turn. All three are mapped when seen.'),
        DeclareLaunchArgument('turn_distance_m', default_value='0.40'),
        DeclareLaunchArgument('after_turn_m', default_value='0.20'),
        DeclareLaunchArgument('max_approach_m', default_value='1.20'),
        DeclareLaunchArgument('run_timeout_s', default_value='120.0'),
        DeclareLaunchArgument('allow_motion', default_value='false'),
        DeclareLaunchArgument('output_dir', default_value='~/lab5_runs/tag_turn'),
        *[RegisterEventHandler(OnProcessExit(target_action=node,
              on_exit=[Shutdown(reason='Tag-turn drive component exited')])) for node in (route,mux,avoidance)],
        avoidance, mux, route,
    ])
