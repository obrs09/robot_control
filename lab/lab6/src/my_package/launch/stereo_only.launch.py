"""Lab 6 stereo localization with the standalone cube_detector node."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def stereo_nodes(context):
    files = {}
    for key in ('left_yaml', 'right_yaml', 'left_tag_params', 'right_tag_params'):
        path = Path(LaunchConfiguration(key).perform(context)).expanduser().resolve()
        if not path.is_file():
            raise FileNotFoundError(f'Missing {key} file: {path}')
        files[key] = path

    cameras, rectifiers, tags = [], [], []
    for side, frame in (('left', 'camera'), ('right', 'camera_right')):
        topic = f'/stereo/{side}'
        cameras.append(Node(
            package='v4l2_camera', executable='v4l2_camera_node',
            name=f'{side}_camera', output='screen',
            parameters=[{
                'video_device': LaunchConfiguration(f'{side}_device'),
                'image_size': [1280, 720],
                'pixel_format': 'YUYV',
                'frame_rate': 30.0,
                'camera_frame_id': frame,
                'camera_info_url': files[f'{side}_yaml'].as_uri(),
            }],
            remappings=[('image_raw', f'{topic}/image_raw'),
                        ('camera_info', f'{topic}/camera_info')],
        ))
        rectifiers.append(Node(
            package='image_proc', executable='rectify_node',
            name=f'{side}_rectifier', output='screen',
            remappings=[('image', f'{topic}/image_raw'),
                        ('camera_info', f'{topic}/camera_info'),
                        ('image_rect', f'{topic}/image_rect')],
        ))
        tags.append(Node(
            package='apriltag_ros', executable='apriltag_node',
            name=f'apriltag_{side}', output='screen',
            parameters=[str(files[f'{side}_tag_params'])],
            remappings=[('image_rect', f'{topic}/image_rect'),
                        ('camera_info', f'{topic}/camera_info'),
                        ('detections', f'/detections/{side}')],
        ))

    detector = Node(
        package='cube_detector', executable='stereo_cube_world_manual',
        name='stereo_cube_world_manual', output='screen', emulate_tty=True,
        parameters=[{
            'left_calibration_file': str(files['left_yaml']),
            'right_calibration_file': str(files['right_yaml']),
            'left_tag_frame': 'tag_left',
            'right_tag_frame': 'tag_right',
            'show_windows': ParameterValue(LaunchConfiguration('show_windows'), value_type=bool),
        }],
    )
    return [*cameras, *rectifiers, *tags, detector]


def generate_launch_description():
    calibration = Path(get_package_share_directory('my_package')) / 'calibrationdata'
    desktop = Path.home() / 'Desktop'
    defaults = {
        'left_yaml': str(calibration / 'ost_left.yaml'),
        'right_yaml': str(calibration / 'ost_right.yaml'),
        'left_tag_params': str(desktop / 'apriltag_left_params.yaml'),
        'right_tag_params': str(desktop / 'apriltag_right_params.yaml'),
        'left_device': '/dev/video0',
        'right_device': '/dev/video2',
        'show_windows': 'true',
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()],
        OpaqueFunction(function=stereo_nodes),
    ])
