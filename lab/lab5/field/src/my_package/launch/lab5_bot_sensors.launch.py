"""Start the Create 2, USB camera and tag detector together on the robot."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ros2launch.api import get_share_file_path_from_package


def generate_launch_description():
    base = get_share_file_path_from_package(package_name="create_bringup", file_name="create_2.launch")
    vision = Path(get_package_share_directory("my_package")) / "launch" / "lab5_maze_perception.launch.py"
    return LaunchDescription([
        DeclareLaunchArgument("video_device", default_value="/dev/video0"),
        DeclareLaunchArgument("camera_info_url", description="File URL for the saved 1280x720 camera intrinsics"),
        IncludeLaunchDescription(AnyLaunchDescriptionSource(str(base))),
        Node(
            package="v4l2_camera", executable="v4l2_camera_node", output="screen",
            parameters=[{
                "video_device": ParameterValue(LaunchConfiguration("video_device"), value_type=str),
                "pixel_format": "YUYV", "image_size": [1280, 720], "output_encoding": "mono8",
                "camera_frame_id": "camera",
                "camera_info_url": ParameterValue(LaunchConfiguration("camera_info_url"), value_type=str),
            }],
            remappings=[("image_raw", "/camera/image_raw"), ("camera_info", "/camera/camera_info")],
        ),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(vision))),
    ])
