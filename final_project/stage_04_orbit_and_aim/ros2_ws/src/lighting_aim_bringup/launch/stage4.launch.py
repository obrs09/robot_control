from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('lighting_aim_bringup'))
    previous = Path(get_package_share_directory('lighting_tracking_bringup'))
    config = str(share/'config/stage4.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('auto_start', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(previous/'launch/stage3.launch.py')),
            launch_arguments={
                'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz'),
                'world': str(share/'worlds/stage4.sdf'), 'world_name': 'stage4',
                'rviz_config': str(share/'rviz/stage4.rviz'),
                'mast_hold_topic': '/mast/safety_hold',
            }.items()),
        Node(package='lighting_aim_control', executable='aim_controller', output='screen',
             parameters=[config, {'use_sim_time': True}]),
        Node(package='lighting_mast_manager', executable='mast_manager', output='screen',
             parameters=[config, {'use_sim_time': True,
                 'auto_start': ParameterValue(LaunchConfiguration('auto_start'), value_type=bool)}]),
    ])

