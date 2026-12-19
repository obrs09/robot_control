"""Start the Lab 5 Create 2, rectified USB camera and AprilTag TF inputs for Lab 7."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ros2launch.api import get_share_file_path_from_package

from lab7_competition.course import Course, default_course, mobile_camera_file
from lab7_competition.station_tags import detector_file, mobile_tag_parameters


def include_create(context):
    # The driver's own "config" must resolve to the Create ROS parameter file.
    # Drop an inherited legacy course argument only inside this scoped group.
    context.launch_configurations.pop('config', None)
    driver = get_share_file_path_from_package(package_name='create_bringup', file_name='create_2.launch')
    return [IncludeLaunchDescription(AnyLaunchDescriptionSource(str(driver)))]


def setup(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    share = Path(get_package_share_directory('lab7_competition'))
    course = Course(arg('lab7_course'), base_only=True)
    mobile = course.mobile
    actions = []
    if arg('start_base') == 'true':
        actions.append(GroupAction(scoped=True, actions=[OpaqueFunction(function=include_create)]))
    if arg('start_camera') == 'true':
        info_url = arg('camera_info_url') or mobile_camera_file(course, share/'config').as_uri()
        actions.append(Node(package='v4l2_camera',executable='v4l2_camera_node',output='screen',
            parameters=[{'video_device':arg('video_device') or mobile.get('video_device','/dev/video0'),'pixel_format':'YUYV','image_size':[1280,720],
                         'output_encoding':'mono8','camera_frame_id':mobile['camera_frame'],
                         'camera_info_url':info_url}],
            remappings=[('image_raw','/camera/image_raw'),('camera_info','/camera/camera_info')]))
    params = [detector_file(mobile_tag_parameters(share/'config/mobile_tags_lab5.yaml', mobile))]
    actions.extend([
        Node(package='image_proc',executable='rectify_node',namespace='camera',name='lab7_rectify',
             output='screen',additional_env={'OPENCV_FOR_THREADS_NUM':'1'},
             remappings=[('image','/camera/image_raw'),('camera_info','/camera/camera_info'),
                         ('image_rect','/camera/image_rect')]),
        Node(package='apriltag_ros',executable='apriltag_node',name='apriltag',output='screen',
             parameters=params,remappings=[('image_rect','/camera/image_rect'),('camera_info','/camera/camera_info')])
    ])
    return actions


def generate_launch_description():
    share = Path(get_package_share_directory('lab7_competition'))
    return LaunchDescription([
        DeclareLaunchArgument('lab7_course', default_value=LaunchConfiguration(
            'config', default=str(default_course(share/'config/course.yaml')))),
        DeclareLaunchArgument('start_base',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('start_camera',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('video_device',default_value=''),
        DeclareLaunchArgument('camera_info_url',default_value=''),
        OpaqueFunction(function=setup)])
