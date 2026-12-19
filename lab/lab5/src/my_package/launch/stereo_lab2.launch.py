#!/usr/bin/env python3
"""Launch two mono-calibrated cameras, two AprilTag nodes and world XYZ.

Copy to the EXISTING package providing the original launch file:
    <workspace>/src/my_package/launch/stereo_lab2.launch.py
Run with:
    ros2 launch my_package stereo_lab2.launch.py
"""

from pathlib import Path
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    desktop = Path.home() / 'Desktop'
    left_yaml = desktop / 'calibration/left/left.yaml'
    right_yaml = desktop / 'calibration/right/right.yaml'
    left_tag_params = desktop / 'apriltag_left_params.yaml'
    right_tag_params = desktop / 'apriltag_right_params.yaml'

    for file in (left_yaml, right_yaml, left_tag_params, right_tag_params):
        if not file.is_file():
            raise FileNotFoundError(f'Missing Lab 2 file: {file}')

    left_camera = Node(
        package='v4l2_camera', executable='v4l2_camera_node',
        name='left_camera', output='screen',
        parameters=[{
            'video_device': '/dev/video0',
            'image_size': [1280, 720],
            'pixel_format': 'YUYV',
            'frame_rate': 30.0,
            'camera_frame_id': 'camera',
            'camera_info_url': left_yaml.as_uri(),
        }],
        remappings=[
            ('image_raw', '/stereo/left/image_raw'),
            ('camera_info', '/stereo/left/camera_info'),
        ],
    )
    right_camera = Node(
        package='v4l2_camera', executable='v4l2_camera_node',
        name='right_camera', output='screen',
        parameters=[{
            'video_device': '/dev/video2',
            'image_size': [1280, 720],
            'pixel_format': 'YUYV',
            'frame_rate': 30.0,
            'camera_frame_id': 'camera_right',
            'camera_info_url': right_yaml.as_uri(),
        }],
        remappings=[
            ('image_raw', '/stereo/right/image_raw'),
            ('camera_info', '/stereo/right/camera_info'),
        ],
    )

    left_rectifier = Node(
        package='image_proc', executable='rectify_node',
        name='left_rectifier', output='screen',
        remappings=[
            ('image', '/stereo/left/image_raw'),
            ('camera_info', '/stereo/left/camera_info'),
            ('image_rect', '/stereo/left/image_rect'),
        ],
    )
    right_rectifier = Node(
        package='image_proc', executable='rectify_node',
        name='right_rectifier', output='screen',
        remappings=[
            ('image', '/stereo/right/image_raw'),
            ('camera_info', '/stereo/right/camera_info'),
            ('image_rect', '/stereo/right/image_rect'),
        ],
    )

    # Both see physical ID 1, but TF child names MUST be distinct.
    # The parameter file root keys match each node's name.
    left_apriltag = Node(
        package='apriltag_ros', executable='apriltag_node',
        name='apriltag_left', output='screen',
        parameters=[str(left_tag_params)],
        remappings=[
            ('image_rect', '/stereo/left/image_rect'),
            ('camera_info', '/stereo/left/camera_info'),
            ('detections', '/detections/left'),
        ],
    )
    right_apriltag = Node(
        package='apriltag_ros', executable='apriltag_node',
        name='apriltag_right', output='screen',
        parameters=[str(right_tag_params)],
        remappings=[
            ('image_rect', '/stereo/right/image_rect'),
            ('camera_info', '/stereo/right/camera_info'),
            ('detections', '/detections/right'),
        ],
    )

    cube_world_detector = Node(
        package='cube_detector', executable='stereo_cube_world_manual',
        name='stereo_cube_world_manual', output='screen', emulate_tty=True,
        parameters=[{
            'left_calibration_file': str(left_yaml),
            'right_calibration_file': str(right_yaml),
            'left_tag_frame': 'tag_left',
            'right_tag_frame': 'tag_right',
            'show_windows': True,
        }],
    )

    return LaunchDescription([
        left_camera, right_camera,
        left_rectifier, right_rectifier,
        left_apriltag, right_apriltag,
        cube_world_detector,
    ])
