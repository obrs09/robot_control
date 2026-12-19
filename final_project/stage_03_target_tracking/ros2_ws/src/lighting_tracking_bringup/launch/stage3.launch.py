from pathlib import Path
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    share = Path(get_package_share_directory('lighting_tracking_bringup'))
    previous = Path(get_package_share_directory('lighting_bringup'))
    cfg = yaml.safe_load((share / 'config/stage3.yaml').read_text())
    camera, tag, tracking = cfg['camera'], cfg['tag'], cfg['tracking']
    if tag['family'] != 'tag36h11':
        raise ValueError('This stage supports tag36h11 only')
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(previous / 'launch/stage2.launch.py')),
        launch_arguments={
            'gui': LaunchConfiguration('gui').perform(context),
            'rviz': LaunchConfiguration('rviz').perform(context),
            'world': LaunchConfiguration('world').perform(context),
            'world_name': LaunchConfiguration('world_name').perform(context),
            'rviz_config': LaunchConfiguration('rviz_config').perform(context),
            'mast_hold_topic': LaunchConfiguration('mast_hold_topic').perform(context),
            'base_input_topic': LaunchConfiguration('base_input_topic').perform(context),
            'sensor_extension': LaunchConfiguration('sensor_extension').perform(context),
            'server_software_rendering': LaunchConfiguration('server_software_rendering').perform(context),
            'server_render_engine': LaunchConfiguration('server_render_engine').perform(context),
            'camera_width': str(camera['width']), 'camera_height': str(camera['height']),
            'camera_hfov': str(camera['horizontal_fov']), 'camera_rate': str(camera['rate'])
        }.items())
    return [
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', os.pathsep.join(filter(None, [str(share / 'models'), os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')]))),
        simulation,
        Node(package='lighting_camera', executable='camera_parameters', output='screen',
             parameters=[{'use_sim_time': True, **{k: camera[k] for k in
                         ('width', 'height', 'horizontal_fov', 'optical_frame')}}]),
        Node(package='lighting_tag_perception', executable='apriltag_detector', output='screen',
             parameters=[{'use_sim_time': True, 'tag_size': float(tag['size']),
                          'min_side_px': float(tracking['min_side_px']),
                          'max_error_px': float(tracking['max_error_px'])}]),
        Node(package='lighting_tag_perception', executable='target_tracker', output='screen',
             parameters=[{'use_sim_time': True, 'target_id': int(tag['id']),
                          'base_frame': tracking['base_frame'], 'optical_frame': camera['optical_frame'],
                          'timeout_sec': float(tracking['timeout_sec'])}]),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('lighting_tracking_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('world', default_value=str(share/'worlds/stage3.sdf')),
        DeclareLaunchArgument('world_name', default_value='stage3'),
        DeclareLaunchArgument('rviz_config', default_value=str(share/'rviz/stage3.rviz')),
        DeclareLaunchArgument('mast_hold_topic', default_value='/mast_controller/joint_trajectory'),
        DeclareLaunchArgument('base_input_topic', default_value='/teleop/cmd_vel'),
        DeclareLaunchArgument('sensor_extension', default_value=''),
        DeclareLaunchArgument('server_software_rendering', default_value='false'),
        DeclareLaunchArgument('server_render_engine', default_value='ogre'),
        OpaqueFunction(function=setup)])

