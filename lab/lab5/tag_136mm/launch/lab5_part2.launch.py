"""Lab 5 single launch: camera (optional), AprilTag (optional), localization,
route, light obstacle avoidance, and velocity multiplexer.

Default is DRY RUN. Camera is commonly run separately from Pi; if camera is
plugged into the workstation, pass start_camera:=true.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share=get_package_share_directory('my_package')
    config=lambda name:os.path.join(share,'config',name)
    start_camera=LaunchConfiguration('start_camera')
    start_perception=LaunchConfiguration('start_perception')
    return LaunchDescription([
        DeclareLaunchArgument('allow_motion', default_value='false', description='DRY RUN by default. Requires verified geometry and tag map too.'),
        DeclareLaunchArgument('start_camera', default_value='false', description='Only true if the actual robot-mounted camera is accessible from this machine.'),
        DeclareLaunchArgument('start_perception', default_value='true', description='Launch image_proc and apriltag_ros here; false only if already running.'),
        DeclareLaunchArgument('camera_device', default_value='/dev/video4'),
        DeclareLaunchArgument('camera_info_url',default_value='file:///home/student/Desktop/student/src/my_package/calibrationdata/ost.yaml'),
        DeclareLaunchArgument('apriltag_params', default_value=config('lab5_apriltag_params.yaml')),

        Node(package='v4l2_camera',executable='v4l2_camera_node', name='v4l2_camera',
             parameters=[{'video_device': LaunchConfiguration('camera_device'),
                          'image_size': [1280,720], 'pixel_format':'YUYV',
                          'frame_rate':30.0,'camera_frame_id':'camera',
                          'camera_info_url':LaunchConfiguration('camera_info_url')}],
             remappings=[('image_raw','/camera/image_raw'), ('camera_info','/camera/camera_info')],
             output='screen',condition=IfCondition(start_camera)),
        Node(package='image_proc',executable='image_proc',name='image_proc',
             remappings=[('image','/camera/image_raw'),('camera_info','/camera/camera_info'),
                         ('image_rect','/camera/image_rect')],
             output='screen',condition=IfCondition(start_perception)),
        Node(package='apriltag_ros',executable='apriltag_node',name='apriltag',
             parameters=[LaunchConfiguration('apriltag_params')],
             remappings=[('image_rect','/camera/image_rect'),('camera_info','/camera/camera_info')],
             output='screen',condition=IfCondition(start_perception)),

        Node(package='my_package',executable='vision_pose_estimator',name='vision_pose_estimator',
             parameters=[config('lab5_vision.yaml')],output='screen'),
        Node(package='my_package',executable='lab5_route_controller',name='lab5_route_controller',
             parameters=[config('lab5_route.yaml'),{
                 'enable_motion':ParameterValue(LaunchConfiguration('allow_motion'),value_type=bool)}],
             output='screen'),
        Node(package='my_package',executable='obstacle_avoidance_light',name='obstacle_avoidance',
             parameters=[config('lab5_avoidance_light.yaml')],output='screen'),
        Node(package='my_package',executable='lab5_safe_mux',name='vel_mux',
             parameters=[config('lab5_mux.yaml'),{
                 'enable_motion':ParameterValue(LaunchConfiguration('allow_motion'),value_type=bool)}],output='screen'),
    ])
