"""Rectify the monochrome camera stream once and detect the three maze tags."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(get_package_share_directory("my_package")) / "config" / "lab5_apriltag_params.yaml"
    return LaunchDescription([
        Node(
            package="image_proc", executable="rectify_node", namespace="camera",
            name="lab5_rectify", output="screen",
            additional_env={"OPENCV_FOR_THREADS_NUM": "1"},
            remappings=[
                ("image", "/camera/image_raw"),
                ("camera_info", "/camera/camera_info"),
                ("image_rect", "/camera/image_rect"),
            ],
        ),
        Node(
            package="apriltag_ros", executable="apriltag_node", name="apriltag", output="screen",
            parameters=[str(config)],
            remappings=[("image_rect", "/camera/image_rect"), ("camera_info", "/camera/camera_info")],
        ),
    ])
