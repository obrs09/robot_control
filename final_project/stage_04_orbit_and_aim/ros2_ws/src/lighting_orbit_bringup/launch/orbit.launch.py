from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('lighting_orbit_bringup'))
    aim = Path(get_package_share_directory('lighting_aim_bringup'))
    tracking = Path(get_package_share_directory('lighting_tracking_bringup'))
    config = str(aim/'config/stage4.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('world', default_value=str(aim/'worlds/stage4.sdf')),
        DeclareLaunchArgument('world_name', default_value='stage4'),
        DeclareLaunchArgument('rviz_config', default_value=str(share/'rviz/orbit.rviz')),
        DeclareLaunchArgument('base_input_topic', default_value='/base/selected_cmd_vel'),
        DeclareLaunchArgument('sensor_extension', default_value=''),
        DeclareLaunchArgument('server_software_rendering', default_value='false'),
        DeclareLaunchArgument('require_clearance', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(tracking/'launch/stage3.launch.py')),
            launch_arguments={
                'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz'),
                'world': LaunchConfiguration('world'), 'world_name': LaunchConfiguration('world_name'),
                'rviz_config': LaunchConfiguration('rviz_config'),
                'mast_hold_topic': '/mast/safety_hold',
                'base_input_topic': LaunchConfiguration('base_input_topic'),
                'sensor_extension': LaunchConfiguration('sensor_extension'),
                'server_software_rendering': LaunchConfiguration('server_software_rendering'),
            }.items()),
        Node(package='lighting_aim_control', executable='aim_controller', output='screen',
             parameters=[config, {'use_sim_time': True}]),
        Node(package='lighting_mast_manager', executable='mast_manager', output='screen',
             parameters=[config, {'use_sim_time': True, 'auto_start': True}]),
        Node(package='lighting_orbit_control', executable='orbit_controller', output='screen',
             additional_env={'OPENBLAS_NUM_THREADS': '1'},
             parameters=[str(share/'config/orbit.yaml'), {'use_sim_time': True,
                 'require_clearance': ParameterValue(LaunchConfiguration('require_clearance'), value_type=bool)}]),
    ])
