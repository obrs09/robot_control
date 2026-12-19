"""Isolated supervised Lab5 odometry maze trial; defaults to dry-run.

Requires Create 2 bringup and robot-mounted camera to be running on Pi.
Does NOT require or enable unverified AprilTag world mapping.
Never run alongside lab5_part2.launch.py / lab4 velocity multiplexer.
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
    share = get_package_share_directory('my_package')
    config = lambda name: os.path.join(share, 'config', name)
    motion = LaunchConfiguration('allow_motion')
    count = LaunchConfiguration('trial_legs')
    runtime = LaunchConfiguration('max_runtime_s')
    perception = LaunchConfiguration('start_perception')

    return LaunchDescription([
        DeclareLaunchArgument('allow_motion', default_value='false',
                              description='Explicitly arm supervised odom-only trial'),
        DeclareLaunchArgument('trial_legs', default_value='1',
                              description='1=A->B only, 2=through C, 3=through D, 4=through E'),
        DeclareLaunchArgument('max_runtime_s', default_value='60.0',
                              description='Total time limit; choose longer only after testing'),
        DeclareLaunchArgument('start_perception', default_value='true',
                              description='Use existing camera on Pi; start rectify+apriltag here'),

        Node(package='image_proc', executable='rectify_node',
             name='lab5_rectify', output='screen',
             remappings=[('image', '/camera/image_raw'),
                         ('camera_info', '/camera/camera_info'),
                         ('image_rect', '/camera/image_rect')],
             condition=IfCondition(perception)),
        Node(package='apriltag_ros', executable='apriltag_node',
             name='apriltag', output='screen',
             parameters=[config('lab5_apriltag_params.yaml')],
             remappings=[('image_rect', '/camera/image_rect'),
                         ('camera_info', '/camera/camera_info')],
             condition=IfCondition(perception)),
        Node(package='my_package', executable='lab5_odom_trial_controller',
             name='lab5_odom_trial_controller', output='screen',
             parameters=[config('lab5_odom_trial_route.yaml'), {
                 'enable_motion': ParameterValue(motion, value_type=bool),
                 'max_legs': ParameterValue(count, value_type=int),
                 'max_runtime_s': ParameterValue(runtime, value_type=float)}]),
        Node(package='my_package', executable='lab5_goal_b_avoidance',
             name='lab5_goal_b_avoidance', output='screen',
             parameters=[config('lab5_goal_b_avoidance.yaml')]),
        Node(package='my_package', executable='lab5_odom_trial_mux',
             name='vel_mux', output='screen',
             parameters=[config('lab5_odom_trial_mux.yaml'), {
                 'enable_motion': ParameterValue(motion, value_type=bool)}]),
    ])
