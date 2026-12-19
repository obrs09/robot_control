# #!/usr/bin/env python3
# """Launch two mono-calibrated cameras, two AprilTag nodes and world XYZ.

# Copy to the EXISTING package providing the original launch file:
#     <workspace>/src/my_package/launch/stereo_lab2.launch.py
# Run with:
#     ros2 launch my_package stereo_lab2.launch.py
# """

# from pathlib import Path
# from launch import LaunchDescription
# from launch_ros.actions import Node

# import json
# from pathlib import Path

# import yaml
# from launch import LaunchDescription
# from launch.actions import DeclareLaunchArgument, OpaqueFunction
# from launch.conditions import IfCondition
# from launch.substitutions import LaunchConfiguration
# from launch_ros.actions import Node
# from launch_ros.parameter_descriptions import ParameterValue

# DESKTOP = Path.home() / 'Desktop'

# def stereo_nodes(context):
#     desktop = Path.home() / 'Desktop'
#     left_yaml = desktop / 'calibration/left/left.yaml'
#     right_yaml = desktop / 'calibration/right/right.yaml'
#     left_tag_params = desktop / 'apriltag_left_params.yaml'
#     right_tag_params = desktop / 'apriltag_right_params.yaml'

#     for file in (left_yaml, right_yaml, left_tag_params, right_tag_params):
#         if not file.is_file():
#             raise FileNotFoundError(f'Missing Lab 2 file: {file}')

#     left_camera = Node(
#         package='v4l2_camera', executable='v4l2_camera_node',
#         name='left_camera', output='screen',
#         parameters=[{
#             'video_device': '/dev/video0',
#             'image_size': [1280, 720],
#             'pixel_format': 'YUYV',
#             'frame_rate': 30.0,
#             'camera_frame_id': 'camera',
#             'camera_info_url': left_yaml.as_uri(),
#         }],
#         remappings=[
#             ('image_raw', '/stereo/left/image_raw'),
#             ('camera_info', '/stereo/left/camera_info'),
#         ],
#     )
#     right_camera = Node(
#         package='v4l2_camera', executable='v4l2_camera_node',
#         name='right_camera', output='screen',
#         parameters=[{
#             'video_device': '/dev/video2',
#             'image_size': [1280, 720],
#             'pixel_format': 'YUYV',
#             'frame_rate': 30.0,
#             'camera_frame_id': 'camera_right',
#             'camera_info_url': right_yaml.as_uri(),
#         }],
#         remappings=[
#             ('image_raw', '/stereo/right/image_raw'),
#             ('camera_info', '/stereo/right/camera_info'),
#         ],
#     )

#     left_rectifier = Node(
#         package='image_proc', executable='rectify_node',
#         name='left_rectifier', output='screen',
#         remappings=[
#             ('image', '/stereo/left/image_raw'),
#             ('camera_info', '/stereo/left/camera_info'),
#             ('image_rect', '/stereo/left/image_rect'),
#         ],
#     )
#     right_rectifier = Node(
#         package='image_proc', executable='rectify_node',
#         name='right_rectifier', output='screen',
#         remappings=[
#             ('image', '/stereo/right/image_raw'),
#             ('camera_info', '/stereo/right/camera_info'),
#             ('image_rect', '/stereo/right/image_rect'),
#         ],
#     )

#     # Both see physical ID 1, but TF child names MUST be distinct.
#     # The parameter file root keys match each node's name.
#     left_apriltag = Node(
#         package='apriltag_ros', executable='apriltag_node',
#         name='apriltag_left', output='screen',
#         parameters=[str(left_tag_params)],
#         remappings=[
#             ('image_rect', '/stereo/left/image_rect'),
#             ('camera_info', '/stereo/left/camera_info'),
#             ('detections', '/detections/left'),
#         ],
#     )
#     right_apriltag = Node(
#         package='apriltag_ros', executable='apriltag_node',
#         name='apriltag_right', output='screen',
#         parameters=[str(right_tag_params)],
#         remappings=[
#             ('image_rect', '/stereo/right/image_rect'),
#             ('camera_info', '/stereo/right/camera_info'),
#             ('detections', '/detections/right'),
#         ],
#     )

#     cube_world_detector = Node(
#         package='cube_detector', executable='stereo_cube_world_manual',
#         name='stereo_cube_world_manual', output='screen', emulate_tty=True,
#         parameters=[{
#             'left_calibration_file': str(left_yaml),
#             'right_calibration_file': str(right_yaml),
#             'left_tag_frame': 'tag_left',
#             'right_tag_frame': 'tag_right',
#             'show_windows': True,
#         }],
#     )

#     return LaunchDescription([
#         left_camera, right_camera,
#         left_rectifier, right_rectifier,
#         left_apriltag, right_apriltag,
#         cube_world_detector,
#     ])
# def typed(name, kind):
#     return ParameterValue(LaunchConfiguration(name), value_type=kind)

# def action_nodes(context):
#     strings = (
#         'base_frame', 'tag_frame', 'base_from_tag_xyz_m', 'base_from_tag_quat_xyzw',
#         'tcp_rpy_rad', 'grasp_offset_z_m', 'travel_z_m', 'workspace_min_m',
#         'workspace_max_m', 'arm_ns', 'log_dir',
#     )
#     flags = ('enable_motion', 'verify_place')
#     floats = ('placement_tolerance_m', 'travel_speed_mm_s', 'descent_speed_mm_s')
#     # Keep optional empty values at their declared node defaults in Humble.
#     params = {name: typed(name, str) for name in strings
#               if LaunchConfiguration(name).perform(context).strip()}
#     params.update({name: typed(name, bool) for name in flags})
#     params.update({name: typed(name, float) for name in floats})
#     return [Node(package='lab6_pick_place', executable='pick_place_server',
#                  output='screen', parameters=[params])]

# def generate_launch_description():
#     args = {
#         # ---- Lab 2 stereo pipeline (defaults = the working Lab 2 files)
#         'start_stereo': ('true', 'Launch the Lab 2 cameras, AprilTag nodes and cube detector.'),
#         'left_device': ('/dev/video0', 'Left V4L2 device.'),
#         'right_device': ('/dev/video2', 'Right V4L2 device.'),
#         'left_yaml': (str(DESKTOP / 'calibration/left/left.yaml'), 'Left camera calibration (Lab 2).'),
#         'right_yaml': (str(DESKTOP / 'calibration/right/right.yaml'), 'Right camera calibration (Lab 2).'),
#         'left_tag_params': (str(DESKTOP / 'apriltag_left_params.yaml'), 'Left AprilTag params (root key apriltag_left).'),
#         'right_tag_params': (str(DESKTOP / 'apriltag_right_params.yaml'), 'Right AprilTag params (root key apriltag_right).'),
#         'detector_package': ('lab6_pick_place',
#                              'Package of stereo_cube_world_manual. lab6_pick_place publishes '
#                              '/stereo/cube_detection (needed by the action); cube_detector (Lab 2) does not.'),
#         'show_windows': ('true', 'Show the OpenCV detector windows.'),
#         'max_reprojection_px': ('3.0', 'Maximum detector reprojection error per camera, in pixels.'),
#         # ---- Lab 6 action server (same arguments as before; lab6_all.launch.py sets them)
#         'base_frame': ('link_base', 'Frame name for Cartesian poses in the robot base.'),
#         'tag_frame': ('tag_left', 'Left AprilTag TF frame and reconstructed cube frame.'),
#         'right_tag_frame': ('tag_right', 'Right AprilTag TF frame.'),
#         'base_from_tag_xyz_m': ('', 'AprilTag origin in the robot base frame, JSON [x,y,z], in m.'),
#         'base_from_tag_quat_xyzw': ('', 'Rotation of AprilTag axes into base, JSON [x,y,z,w].'),
#         'tcp_rpy_rad': ('', 'Top-down TCP orientation, JSON [roll,pitch,yaw] in rad.'),
#         'grasp_offset_z_m': ('', 'Base Z offset from observed cube point to grasp TCP, in m.'),
#         'travel_z_m': ('', 'Absolute safe TCP height in the base frame, in m.'),
#         'workspace_min_m': ('', 'Minimum TCP position, JSON [x,y,z] in m.'),
#         'workspace_max_m': ('', 'Maximum TCP position, JSON [x,y,z] in m.'),
#         'arm_ns': ('/ufactory', 'Namespace of the running Lite 6 driver.'),
#         'enable_motion': ('false', 'Allow physical motion for goals with dry_run=false.'),
#         'verify_place': ('true', 'Use stereo observations to verify the placed cube.'),
#         'placement_tolerance_m': ('0.025', 'Maximum visual placement error in m.'),
#         'travel_speed_mm_s': ('25.0', 'Cartesian transfer speed in mm/s.'),
#         'descent_speed_mm_s': ('12.0', 'Cartesian descent speed in mm/s.'),
#         'log_dir': ('~/lab6_pick_logs', 'Output directory for one JSONL file per action goal.'),
#     }
#     return LaunchDescription([
#         *[DeclareLaunchArgument(name, default_value=default, description=description)
#           for name, (default, description) in args.items()],
#         OpaqueFunction(function=stereo_nodes, condition=IfCondition(LaunchConfiguration('start_stereo'))),
#         OpaqueFunction(function=action_nodes),
#     ])

# """Lab 2 stereo pipeline (the setup that detected the cube well) + the Lab 6 pick-and-place Action.

# Drop-in replacement for lab6_pick_place's launch/stereo_lab2.launch.py: it accepts every launch
# argument that lab6_all.launch.py passes, so nothing else has to change.

# What is taken from the working Lab 2 launch file:
#   * camera calibration   ~/Desktop/calibration/left/left.yaml, ~/Desktop/calibration/right/right.yaml
#   * AprilTag parameters  ~/Desktop/apriltag_left_params.yaml, ~/Desktop/apriltag_right_params.yaml
#     (passed straight to apriltag_left / apriltag_right, as in Lab 2)
#   * same cameras, devices, image size, rectifiers, tag nodes and topic names

# What Lab 6 needs on top of Lab 2:
#   * the cube detector must PUBLISH /stereo/cube_detection (the action server reads it).
#     The Lab 2 detector (package cube_detector) only draws windows and prints XYZ, so by default
#     the detector from lab6_pick_place is used: same detection code, plus that publisher.
#   * the /pick_place_cube action server (pick_place_server) with the calibration arguments.

# Run through lab6_all.launch.py as before, or directly:
#   ros2 launch lab6_pick_place stereo_lab2.launch.py base_from_tag_xyz_m:='[0.1818, 0.2365, -0.005]' ...
# """

# from pathlib import Path

# from launch import LaunchDescription
# from launch.actions import DeclareLaunchArgument, OpaqueFunction
# from launch.conditions import IfCondition
# from launch.substitutions import LaunchConfiguration
# from launch_ros.actions import Node
# from launch_ros.parameter_descriptions import ParameterValue

# DESKTOP = Path.home() / 'Desktop'


# def typed(name, kind):
#     return ParameterValue(LaunchConfiguration(name), value_type=kind)


# def path_arg(context, name):
#     return Path(LaunchConfiguration(name).perform(context)).expanduser().resolve()


# def stereo_nodes(context):
#     """Exactly the Lab 2 pipeline, with the file paths and devices exposed as arguments."""
#     left_yaml = path_arg(context, 'left_yaml')
#     right_yaml = path_arg(context, 'right_yaml')
#     left_tag_params = path_arg(context, 'left_tag_params')
#     right_tag_params = path_arg(context, 'right_tag_params')

#     for file in (left_yaml, right_yaml, left_tag_params, right_tag_params):
#         if not file.is_file():
#             raise FileNotFoundError(f'Missing Lab 2 file: {file}')

#     left_camera = Node(
#         package='v4l2_camera', executable='v4l2_camera_node',
#         name='left_camera', output='screen',
#         parameters=[{
#             'video_device': typed('left_device', str),
#             'image_size': [1280, 720],
#             'pixel_format': 'YUYV',
#             'frame_rate': 30.0,
#             'camera_frame_id': 'camera',
#             'camera_info_url': left_yaml.as_uri(),
#         }],
#         remappings=[
#             ('image_raw', '/stereo/left/image_raw'),
#             ('camera_info', '/stereo/left/camera_info'),
#         ],
#     )
#     right_camera = Node(
#         package='v4l2_camera', executable='v4l2_camera_node',
#         name='right_camera', output='screen',
#         parameters=[{
#             'video_device': typed('right_device', str),
#             'image_size': [1280, 720],
#             'pixel_format': 'YUYV',
#             'frame_rate': 30.0,
#             'camera_frame_id': 'camera_right',
#             'camera_info_url': right_yaml.as_uri(),
#         }],
#         remappings=[
#             ('image_raw', '/stereo/right/image_raw'),
#             ('camera_info', '/stereo/right/camera_info'),
#         ],
#     )

#     left_rectifier = Node(
#         package='image_proc', executable='rectify_node',
#         name='left_rectifier', output='screen',
#         remappings=[
#             ('image', '/stereo/left/image_raw'),
#             ('camera_info', '/stereo/left/camera_info'),
#             ('image_rect', '/stereo/left/image_rect'),
#         ],
#     )
#     right_rectifier = Node(
#         package='image_proc', executable='rectify_node',
#         name='right_rectifier', output='screen',
#         remappings=[
#             ('image', '/stereo/right/image_raw'),
#             ('camera_info', '/stereo/right/camera_info'),
#             ('image_rect', '/stereo/right/image_rect'),
#         ],
#     )

#     # Both see physical ID 1, but TF child names MUST be distinct.
#     # The parameter file root keys match each node's name (as in Lab 2).
#     left_apriltag = Node(
#         package='apriltag_ros', executable='apriltag_node',
#         name='apriltag_left', output='screen',
#         parameters=[str(left_tag_params)],
#         remappings=[
#             ('image_rect', '/stereo/left/image_rect'),
#             ('camera_info', '/stereo/left/camera_info'),
#             ('detections', '/detections/left'),
#         ],
#     )
#     right_apriltag = Node(
#         package='apriltag_ros', executable='apriltag_node',
#         name='apriltag_right', output='screen',
#         parameters=[str(right_tag_params)],
#         remappings=[
#             ('image_rect', '/stereo/right/image_rect'),
#             ('camera_info', '/stereo/right/camera_info'),
#             ('detections', '/detections/right'),
#         ],
#     )

#     cube_world_detector = Node(
#         package=LaunchConfiguration('detector_package').perform(context),
#         executable='stereo_cube_world_manual',
#         name='stereo_cube_world_manual', output='screen', emulate_tty=True,
#         parameters=[{
#             'left_calibration_file': str(left_yaml),
#             'right_calibration_file': str(right_yaml),
#             'left_tag_frame': typed('tag_frame', str),
#             'right_tag_frame': typed('right_tag_frame', str),
#             'show_windows': typed('show_windows', bool),
#             'max_reprojection_px': typed('max_reprojection_px', float),
#         }],
#     )

#     return [
#         left_camera, right_camera,
#         left_rectifier, right_rectifier,
#         left_apriltag, right_apriltag,
#         cube_world_detector,
#     ]


# def action_nodes(context):
#     """The Lab 6 /pick_place_cube action server (unchanged from the Lab 6 launch file)."""
#     strings = (
#         'base_frame', 'tag_frame', 'base_from_tag_xyz_m', 'base_from_tag_quat_xyzw',
#         'tcp_rpy_rad', 'grasp_offset_z_m', 'travel_z_m', 'workspace_min_m',
#         'workspace_max_m', 'arm_ns', 'log_dir',
#     )
#     flags = ('enable_motion', 'verify_place')
#     floats = ('placement_tolerance_m', 'travel_speed_mm_s', 'descent_speed_mm_s')
#     # Keep optional empty values at their declared node defaults in Humble.
#     params = {name: typed(name, str) for name in strings
#               if LaunchConfiguration(name).perform(context).strip()}
#     params.update({name: typed(name, bool) for name in flags})
#     params.update({name: typed(name, float) for name in floats})
#     return [Node(package='lab6_pick_place', executable='pick_place_server',
#                  output='screen', parameters=[params])]


# def generate_launch_description():
#     args = {
#         # ---- Lab 2 stereo pipeline (defaults = the working Lab 2 files)
#         'start_stereo': ('true', 'Launch the Lab 2 cameras, AprilTag nodes and cube detector.'),
#         'left_device': ('/dev/video0', 'Left V4L2 device.'),
#         'right_device': ('/dev/video2', 'Right V4L2 device.'),
#         'left_yaml': (str(DESKTOP / 'calibration/left/left.yaml'), 'Left camera calibration (Lab 2).'),
#         'right_yaml': (str(DESKTOP / 'calibration/right/right.yaml'), 'Right camera calibration (Lab 2).'),
#         'left_tag_params': (str(DESKTOP / 'apriltag_left_params.yaml'), 'Left AprilTag params (root key apriltag_left).'),
#         'right_tag_params': (str(DESKTOP / 'apriltag_right_params.yaml'), 'Right AprilTag params (root key apriltag_right).'),
#         'detector_package': ('lab6_pick_place',
#                              'Package of stereo_cube_world_manual. lab6_pick_place publishes '
#                              '/stereo/cube_detection (needed by the action); cube_detector (Lab 2) does not.'),
#         'show_windows': ('true', 'Show the OpenCV detector windows.'),
#         'max_reprojection_px': ('3.0', 'Maximum detector reprojection error per camera, in pixels.'),
#         # ---- Lab 6 action server (same arguments as before; lab6_all.launch.py sets them)
#         'base_frame': ('link_base', 'Frame name for Cartesian poses in the robot base.'),
#         'tag_frame': ('tag_left', 'Left AprilTag TF frame and reconstructed cube frame.'),
#         'right_tag_frame': ('tag_right', 'Right AprilTag TF frame.'),
#         'base_from_tag_xyz_m': ('', 'AprilTag origin in the robot base frame, JSON [x,y,z], in m.'),
#         'base_from_tag_quat_xyzw': ('', 'Rotation of AprilTag axes into base, JSON [x,y,z,w].'),
#         'tcp_rpy_rad': ('', 'Top-down TCP orientation, JSON [roll,pitch,yaw] in rad.'),
#         'grasp_offset_z_m': ('', 'Base Z offset from observed cube point to grasp TCP, in m.'),
#         'travel_z_m': ('', 'Absolute safe TCP height in the base frame, in m.'),
#         'workspamotion': ('false', 'Allow physical motion for goals with dry_run=false.'),
#         'verify_place': ('true', 'Use stereo observations to verify the placed cube.'),
#         'placement_tolerance_m': ('0.025', 'Maximum visual placement error in m.'),
#         'travel_speed_mm_s': ('25.0', 'Cartesian transfer speed in mm/s.'),
#         'descent_speed_mm_s': ('12.0', 'Cartesian descent speed in mm/s.'),
#         'log_dir': ('~/lab6_pick_logs', 'Output directory for one JSONL file per action goal.'),
#     }
#     return LaunchDescription([
#         *[DeclareLaunchArgument(name, default_value=default, description=description)
#           for name, (default, description) in args.items()],
#         OpaqueFunction(function=stereo_nodes, condition=IfCondition(LaunchConfiguration('start_stereo'))),
#         OpaqueFunction(function=action_nodes),
#     ])ce_min_m': ('', 'Minimum TCP position, JSON [x,y,z] in m.'),
#         'workspace_max_m': ('', 'Maximum TCP position, JSON [x,y,z] in m.'),
#         'arm_ns': ('/ufactory', 'Namespace of the running Lite 6 driver.'),
#         'enable_motion': ('false', 'Allow physical motion for goals with dry_run=false.'),
#         'verify_place': ('true', 'Use stereo observations to verify the placed cube.'),
#         'placement_tolerance_m': ('0.025', 'Maximum visual placement error in m.'),
#         'travel_speed_mm_s': ('25.0', 'Cartesian transfer speed in mm/s.'),
#         'descent_speed_mm_s': ('12.0', 'Cartesian descent speed in mm/s.'),
#         'log_dir': ('~/lab6_pick_logs', 'Output directory for one JSONL file per action goal.'),
#     }
#     return LaunchDescription([
#         *[DeclareLaunchArgument(name, default_value=default, description=description)
#           for name, (default, description) in args.items()],
#         OpaqueFunction(function=stereo_nodes, condition=IfCondition(LaunchConfiguration('start_stereo'))),
#         OpaqueFunction(function=action_nodes),
#     ])

#!/usr/bin/env python3
"""Lab 2 stereo pipeline (the setup that detected the cube well) + the Lab 6 pick-and-place Action.

Drop-in replacement for lab6_pick_place's launch/stereo_lab2.launch.py: it accepts every launch
argument that lab6_all.launch.py passes, so nothing else has to change.

What is taken from the working Lab 2 launch file:
  * camera calibration   ~/Desktop/calibration/left/left.yaml, ~/Desktop/calibration/right/right.yaml
  * AprilTag parameters  ~/Desktop/apriltag_left_params.yaml, ~/Desktop/apriltag_right_params.yaml
    (passed straight to apriltag_left / apriltag_right, as in Lab 2)
  * same cameras, devices, image size, rectifiers, tag nodes and topic names

What Lab 6 needs on top of Lab 2:
  * the cube detector must PUBLISH /stereo/cube_detection (the action server reads it).
    The Lab 2 detector (package cube_detector) only draws windows and prints XYZ, so by default
    the detector from lab6_pick_place is used: same detection code, plus that publisher.
  * the /pick_place_cube action server (pick_place_server) with the calibration arguments.

Run through lab6_all.launch.py as before, or directly:
  ros2 launch lab6_pick_place stereo_lab2.launch.py base_from_tag_xyz_m:='[0.1818, 0.2365, -0.005]' ...
"""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

DESKTOP = Path.home() / 'Desktop'


def typed(name, kind):
    return ParameterValue(LaunchConfiguration(name), value_type=kind)


def path_arg(context, name):
    return Path(LaunchConfiguration(name).perform(context)).expanduser().resolve()


def stereo_nodes(context):
    """Exactly the Lab 2 pipeline, with the file paths and devices exposed as arguments."""
    left_yaml = path_arg(context, 'left_yaml')
    right_yaml = path_arg(context, 'right_yaml')
    left_tag_params = path_arg(context, 'left_tag_params')
    right_tag_params = path_arg(context, 'right_tag_params')

    for file in (left_yaml, right_yaml, left_tag_params, right_tag_params):
        if not file.is_file():
            raise FileNotFoundError(f'Missing Lab 2 file: {file}')

    left_camera = Node(
        package='v4l2_camera', executable='v4l2_camera_node',
        name='left_camera', output='screen',
        parameters=[{
            'video_device': typed('left_device', str),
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
            'video_device': typed('right_device', str),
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
    # The parameter file root keys match each node's name (as in Lab 2).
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
        package=LaunchConfiguration('detector_package').perform(context),
        executable='stereo_cube_world_manual',
        name='stereo_cube_world_manual', output='screen', emulate_tty=True,
        parameters=[{
            'left_calibration_file': str(left_yaml),
            'right_calibration_file': str(right_yaml),
            'left_tag_frame': typed('tag_frame', str),
            'right_tag_frame': typed('right_tag_frame', str),
            'show_windows': typed('show_windows', bool),
            'max_reprojection_px': typed('max_reprojection_px', float),
        }],
    )

    # cube_world_detector = Node(
    #     package='cube_detector', executable='stereo_cube_world_manual',
    #     name='stereo_cube_world_manual', output='screen', emulate_tty=True,
    #     parameters=[{
    #         'left_calibration_file': str(left_yaml),
    #         'right_calibration_file': str(right_yaml),
    #         'left_tag_frame': 'tag_left',
    #         'right_tag_frame': 'tag_right',
    #         'show_windows': True,
    #         'max_reprojection_px': typed('max_reprojection_px', float),
    #     }],
    # )

    return [
        left_camera, right_camera,
        left_rectifier, right_rectifier,
        left_apriltag, right_apriltag,
        cube_world_detector,
    ]


def action_nodes(context):
    """The Lab 6 /pick_place_cube action server (unchanged from the Lab 6 launch file)."""
    strings = (
        'base_frame', 'tag_frame', 'base_from_tag_xyz_m', 'base_from_tag_quat_xyzw',
        'tcp_rpy_rad', 'grasp_offset_z_m', 'travel_z_m', 'workspace_min_m',
        'workspace_max_m', 'arm_ns', 'log_dir',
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
        # ---- Lab 2 stereo pipeline (defaults = the working Lab 2 files)
        'start_stereo': ('true', 'Launch the Lab 2 cameras, AprilTag nodes and cube detector.'),
        'left_device': ('/dev/video0', 'Left V4L2 device.'),
        'right_device': ('/dev/video2', 'Right V4L2 device.'),
        'left_yaml': (str(DESKTOP / 'calibration/left/left.yaml'), 'Left camera calibration (Lab 2).'),
        'right_yaml': (str(DESKTOP / 'calibration/right/right.yaml'), 'Right camera calibration (Lab 2).'),
        'left_tag_params': (str(DESKTOP / 'apriltag_left_params.yaml'), 'Left AprilTag params (root key apriltag_left).'),
        'right_tag_params': (str(DESKTOP / 'apriltag_right_params.yaml'), 'Right AprilTag params (root key apriltag_right).'),
        'detector_package': ('lab6_pick_place',
                             'Package of stereo_cube_world_manual. lab6_pick_place publishes '
                             '/stereo/cube_detection (needed by the action); cube_detector (Lab 2) does not.'),
        'show_windows': ('true', 'Show the OpenCV detector windows.'),
        'max_reprojection_px': ('3.0', 'Maximum detector reprojection error per camera, in pixels.'),
        # ---- Lab 6 action server (same arguments as before; lab6_all.launch.py sets them)
        'base_frame': ('link_base', 'Frame name for Cartesian poses in the robot base.'),
        'tag_frame': ('tag_left', 'Left AprilTag TF frame and reconstructed cube frame.'),
        'right_tag_frame': ('tag_right', 'Right AprilTag TF frame.'),
        'base_from_tag_xyz_m': ('', 'AprilTag origin in the robot base frame, JSON [x,y,z], in m.'),
        'base_from_tag_quat_xyzw': ('', 'Rotation of AprilTag axes into base, JSON [x,y,z,w].'),
        'tcp_rpy_rad': ('', 'Top-down TCP orientation, JSON [roll,pitch,yaw] in rad.'),
        'grasp_offset_z_m': ('', 'Base Z offset from observed cube point to grasp TCP, in m.'),
        'travel_z_m': ('', 'Absolute safe TCP height in the base frame, in m.'),
        'workspace_min_m': ('', 'Minimum TCP position, JSON [x,y,z] in m.'),
        'workspace_max_m': ('', 'Maximum TCP position, JSON [x,y,z] in m.'),
        'arm_ns': ('/ufactory', 'Namespace of the running Lite 6 driver.'),
        'enable_motion': ('false', 'Allow physical motion for goals with dry_run=false.'),
        'verify_place': ('true', 'Use stereo observations to verify the placed cube.'),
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