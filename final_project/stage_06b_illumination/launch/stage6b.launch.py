"""Compose existing stage modules; only the aiming input is offset."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    root = Path(__file__).resolve().parents[1]
    share = lambda name: Path(get_package_share_directory(name))
    nav, lidar = share('lighting_nav2_bringup'), share('lighting_lidar')
    aim_config = str(share('lighting_aim_bringup')/'config/stage4.yaml')
    config = str(root/'config/illumination.yaml')

    def node(package, executable, **kwargs):
        return Node(package=package, executable=executable, output='screen',
                    additional_env={'OPENBLAS_NUM_THREADS': '1'}, **kwargs)

    def module(name):
        return ExecuteProcess(cmd=['/usr/bin/python3', '-s', '-m',
            'lighting_illumination.'+name, '--ros-args', '--params-file', config],
            name=name, output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share('lighting_tracking_bringup')/'launch/stage3.launch.py')),
            launch_arguments={'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz'),
                'world': str(nav/'worlds/stage5b.sdf'), 'world_name': 'stage5b',
                'rviz_config': str(root/'config/stage6b.rviz'), 'sensor_extension': str(lidar/'urdf/lidar.xacro'),
                'server_software_rendering': 'true', 'server_render_engine': 'ogre2',
                'base_input_topic': '/base/safe_cmd_vel', 'mast_hold_topic': '/mast/safety_hold'}.items()),
        node('lighting_aim_control', 'aim_controller', parameters=[aim_config, {'use_sim_time': True}],
             remappings=[('/target/status', '/lighting/target')]),
        node('lighting_mast_manager', 'mast_manager', parameters=[aim_config, {'use_sim_time': True, 'auto_start': True}]),
        node('ros_gz_bridge', 'parameter_bridge', name='lidar_bridge', parameters=[{'config_file': str(lidar/'config/bridge.yaml')}]),
        node('lighting_lidar', 'scan_adapter', parameters=[{'use_sim_time': True}]),
        node('lighting_obstacle_guard', 'obstacle_guard', parameters=[str(share('lighting_navigation_bringup')/'config/protection.yaml'), {'use_sim_time': True}]),
        node('lighting_tag_localization', 'tag_localizer', parameters=[{'use_sim_time': True}]),
        node('lighting_nav2_orbit', 'nav2_orbit', parameters=[{'use_sim_time': True, 'require_clearance': True}]),
        node('lighting_tag_localization', 'nav2_start'),
        module('target_node'), module('beam_node'),
    ])
