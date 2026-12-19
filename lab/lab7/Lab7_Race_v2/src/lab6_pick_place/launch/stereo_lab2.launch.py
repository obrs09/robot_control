#!/usr/bin/env python3
"""Launch the original stereo pipeline and the Lab 6 pick-and-place Action."""

import json
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from lab6_vision.files import stereo_files
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


PACKAGE_DIR = Path(get_package_share_directory('lab6_pick_place'))
COMMON_TAG_CONFIG = PACKAGE_DIR / 'config' / 'apriltag_params.yaml'


def typed(name, kind):
    return ParameterValue(LaunchConfiguration(name), value_type=kind)


def tag_parameters(context, file, frame_arg):
    if file != COMMON_TAG_CONFIG.resolve():
        # Existing per-camera files contain node names, tag settings and TF frames.
        return [str(file)]
    with file.open(encoding='utf-8') as stream:
        params = yaml.safe_load(stream)['apriltag']['ros__parameters']
    # Humble evaluates a YAML sequence string as an array even for one frame.
    frame = LaunchConfiguration(frame_arg).perform(context)
    params['tag']['frames'] = json.dumps([frame])
    params.setdefault('qos_profile', 'sensor_data')
    return [params]


def stereo_nodes(context):
    settings = {name: LaunchConfiguration(name).perform(context)
                for name in ('left_yaml', 'right_yaml', 'left_tag_params', 'right_tag_params')}
    cameras = stereo_files(settings, 'yaml', PACKAGE_DIR / 'calibrationdata')
    tags = stereo_files(settings, 'tag_params', PACKAGE_DIR / 'config', tag_fallback=COMMON_TAG_CONFIG)
    left_yaml, right_yaml = cameras['left'], cameras['right']
    left_tag_params, right_tag_params = tags['left'], tags['right']

    left_camera = Node(
        package='v4l2_camera', executable='v4l2_camera_node',
        name='left_camera', output='screen',
        parameters=[{
            'video_device': typed('left_device', str),
            'image_size': [1280, 720],
            'pixel_format': 'YUYV',
            'time_per_frame': [1, 30],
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
            'video_device': typed('right_device', str),
            'image_size': [1280, 720],
            'pixel_format': 'YUYV',
            'time_per_frame': [1, 30],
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
    left_apriltag = Node(
        package='apriltag_ros', executable='apriltag_node',
        name='apriltag_left', output='screen',
        parameters=tag_parameters(context, left_tag_params, 'tag_frame'),
        remappings=[
            ('image_rect', '/stereo/left/image_rect'),
            ('camera_info', '/stereo/left/camera_info'),
            ('detections', '/detections/left'),
        ],
    )
    right_apriltag = Node(
        package='apriltag_ros', executable='apriltag_node',
        name='apriltag_right', output='screen',
        parameters=tag_parameters(context, right_tag_params, 'right_tag_frame'),
        remappings=[
            ('image_rect', '/stereo/right/image_rect'),
            ('camera_info', '/stereo/right/camera_info'),
            ('detections', '/detections/right'),
        ],
    )

    cube_world_detector = Node(
        package=LaunchConfiguration('detector_package').perform(context), executable='stereo_cube_world_manual',
        name='stereo_cube_world_manual', output='screen', emulate_tty=True,
        parameters=[{
            'left_calibration_file': str(left_yaml),
            'right_calibration_file': str(right_yaml),
            'left_tag_frame': typed('tag_frame', str),
            'right_tag_frame': typed('right_tag_frame', str),
            'show_windows': typed('show_windows', bool),
            'cube_detection_topic': typed('cube_detection_topic', str),
            'max_reprojection_px': typed('max_reprojection_px', float),
        }],
    )

    return [
        left_camera, right_camera,
        left_rectifier, right_rectifier,
        left_apriltag, right_apriltag,
        cube_world_detector,
    ]


def action_nodes(context):
    strings = (
        'base_frame', 'tag_frame', 'base_from_tag_xyz_m', 'base_from_tag_quat_xyzw',
        'tcp_rpy_rad', 'grasp_offset_z_m', 'travel_z_m', 'workspace_min_m',
        'workspace_max_m', 'arm_ns', 'log_dir', 'cube_detection_topic',
    )
    flags = ('enable_motion', 'verify_place')
    floats = ('placement_tolerance_m', 'travel_speed_mm_s', 'descent_speed_mm_s')
    # Keep optional empty values at their declared node defaults in Humble.
    params = {name: typed(name, str) for name in strings
              if LaunchConfiguration(name).perform(context).strip()}
    params.update({name: typed(name, bool) for name in flags})
    params.update({name: typed(name, float) for name in floats})
    return [Node(package='lab6_pick_place', executable='pick_place_server',
                 output='screen', parameters=[params])]


def generate_launch_description():
    args = {
        'start_stereo': ('true', 'Launch the original cameras, AprilTag nodes and detector.'),
        'left_device': ('/dev/video0', 'Left V4L2 device.'),
        'right_device': ('/dev/video2', 'Right V4L2 device.'),
        'left_yaml': ('auto', 'Left monocular calibration YAML.'),
        'right_yaml': ('auto', 'Right monocular calibration YAML.'),
        'left_tag_params': ('auto', 'Left AprilTag parameters; a custom YAML must target apriltag_left.'),
        'right_tag_params': ('auto', 'Right AprilTag parameters; a custom YAML must target apriltag_right.'),
        'detector_package': ('lab6_pick_place', 'Package providing stereo_cube_world_manual and CubeDetection for the action.'),
        'cube_detection_topic': ('/stereo/cube_detection', 'CubeDetection topic shared with the action server.'),
        'show_windows': ('true', 'Show the existing OpenCV detector windows.'),
        'max_reprojection_px': ('3.0', 'Maximum detector reprojection error per camera, in pixels.'),
        'base_frame': ('link_base', 'Frame name for Cartesian poses in the robot base.'),
        'tag_frame': ('tag_left', 'Left AprilTag TF frame and reconstructed cube frame.'),
        'right_tag_frame': ('tag_right', 'Right AprilTag TF frame.'),
        'base_from_tag_xyz_m': ('', 'AprilTag origin in the robot base frame, JSON [x,y,z], in m.'),
        'base_from_tag_quat_xyzw': ('', 'Rotation of AprilTag axes into base, JSON [x,y,z,w].'),
        'tcp_rpy_rad': ('', 'Taught top-down TCP orientation, JSON [roll,pitch,yaw] in rad.'),
        'grasp_offset_z_m': ('', 'Base Z offset from observed cube point to taught grasp TCP, in m.'),
        'travel_z_m': ('', 'Absolute safe TCP height in the base frame, in m.'),
        'workspace_min_m': ('', 'Verified minimum TCP position, JSON [x,y,z] in m.'),
        'workspace_max_m': ('', 'Verified maximum TCP position, JSON [x,y,z] in m.'),
        'arm_ns': ('/ufactory', 'Namespace of an already running Lite 6 position-mode driver.'),
        'enable_motion': ('false', 'Allow physical motion for goals with dry_run=false.'),
        'verify_place': ('true', 'Use subsequent stereo observations to verify the placed cube.'),
        'placement_tolerance_m': ('0.025', 'Maximum visual placement error in m.'),
        'travel_speed_mm_s': ('25.0', 'Cartesian transfer speed in mm/s.'),
        'descent_speed_mm_s': ('12.0', 'Cartesian descent speed in mm/s.'),
        'log_dir': ('~/lab6_pick_logs', 'Output directory for one JSONL file per action goal.'),
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=default, description=description)
          for name, (default, description) in args.items()],
        OpaqueFunction(function=stereo_nodes, condition=IfCondition(LaunchConfiguration('start_stereo'))),
        OpaqueFunction(function=action_nodes),
    ])
