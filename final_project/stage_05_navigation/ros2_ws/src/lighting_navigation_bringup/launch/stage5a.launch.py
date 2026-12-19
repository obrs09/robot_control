from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory('lighting_navigation_bringup'))
    lidar = Path(get_package_share_directory('lighting_lidar'))
    previous = Path(get_package_share_directory('lighting_orbit_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(previous/'launch/orbit.launch.py')),
            launch_arguments={
                'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz'),
                'world': str(share/'worlds/stage5.sdf'), 'world_name': 'stage5',
                'rviz_config': str(share/'rviz/stage5.rviz'),
                'sensor_extension': str(lidar/'urdf/lidar.xacro'),
                'server_software_rendering': 'true',
                'base_input_topic': '/base/safe_cmd_vel', 'require_clearance': 'true',
            }.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='lidar_bridge', output='screen',
             parameters=[{'config_file': str(lidar/'config/bridge.yaml')}]),
        Node(package='lighting_lidar', executable='scan_adapter', output='screen',
             additional_env={'OPENBLAS_NUM_THREADS': '1'}, parameters=[{'use_sim_time': True}]),
        Node(package='lighting_obstacle_guard', executable='obstacle_guard', output='screen',
             additional_env={'OPENBLAS_NUM_THREADS': '1'},
             parameters=[str(share/'config/protection.yaml'), {'use_sim_time': True}]),
    ])
