"""Start the Lab 5 Create 2, rectified USB camera and AprilTag TF inputs for Lab 7."""
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ros2launch.api import get_share_file_path_from_package

from lab7_competition.course import Course, default_course


def setup(context):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    share = Path(get_package_share_directory('lab7_competition'))
    mobile = Course(arg('config')).mobile
    actions = []
    if arg('start_base') == 'true':
        driver = get_share_file_path_from_package(package_name='create_bringup',file_name='create_2.launch')
        actions.append(IncludeLaunchDescription(AnyLaunchDescriptionSource(str(driver))))
    if arg('start_camera') == 'true':
        actions.append(Node(package='v4l2_camera',executable='v4l2_camera_node',output='screen',
            parameters=[{'video_device':arg('video_device'),'pixel_format':'YUYV','image_size':[1280,720],
                         'output_encoding':'mono8','camera_frame_id':mobile['camera_frame'],
                         'camera_info_url':arg('camera_info_url')}],
            remappings=[('image_raw','/camera/image_raw'),('camera_info','/camera/camera_info')]))
    params = [str(share/'config/mobile_tags_lab5.yaml')]
    frames = [str(tag) for tag in mobile.get('tag_world_poses',{})]
    if frames:
        tag_ids = {str(k):value for k,value in mobile.get('tag_ids',{}).items()}
        labels = [str(tag_ids.get(frame,frame)) for frame in frames]
        if not all(label.isdecimal() for label in labels):
            raise ValueError('For a nonnumeric tag TF name, give its printed ID in mobile.tag_ids')
        ids = list(map(int,labels))
        if len(set(ids))!=len(ids):
            raise ValueError('Tag frames need distinct nonnegative printed IDs in mobile.tag_ids')
        size = float(mobile.get('tag_size_m',.136))
        params.append({'tag.ids':ids,'tag.frames':json.dumps(frames),'tag.sizes':[size]*len(ids),'size':size})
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
        DeclareLaunchArgument('config',default_value=str(default_course(share/'config/course.yaml'))),
        DeclareLaunchArgument('start_base',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('start_camera',default_value='true',choices=['true','false']),
        DeclareLaunchArgument('video_device',default_value='/dev/video0'),
        DeclareLaunchArgument('camera_info_url',default_value=(share/'config/mobile_camera_lab5.yaml').as_uri()),
        OpaqueFunction(function=setup)])
