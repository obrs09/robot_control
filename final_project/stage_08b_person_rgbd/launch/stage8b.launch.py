"""Launch the RGB-D head; subject placement is passed only to the Gazebo fixture."""
import importlib.util
import math
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from lighting_person_detection.world import create_world
from lighting_person_rgbd.config import CFG,STAGE


def setup(context):
    xy=[float(LaunchConfiguration(k).perform(context)) for k in ('subject_x','subject_y')]
    if not all(math.isfinite(v) for v in xy):
        raise ValueError('Invalid fixture placement')
    return rgbd_simulation(context,create_world(xy),'lighting_person_rgbd.course')


def rgbd_simulation(context,world,course_module,extra_bridges=(),localizer_module='lighting_person_rgbd.localizer'):
    spec=importlib.util.spec_from_file_location('stage8a_launch', STAGE.parent/'stage_08a_person_detection/launch/stage8a.launch.py')
    composition=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(composition)
    actions=composition.person_simulation(context,world,STAGE/'description/chassis_rgbd.xacro',
        course_module,rgb_topic='/person_rgbd/image',imager=CFG['camera'],
        extra_bridges=['/person_rgbd/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image',
                       '/person_rgbd/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',*extra_bridges],
        extra_remaps=[('/person_rgbd/depth_image','/base_camera/depth/image_raw'),
                      ('/person_rgbd/camera_info','/base_camera/depth/camera_info')])
    actions.append(ExecuteProcess(cmd=['/usr/bin/python3','-s','-m',localizer_module,
        '--ros-args','-p','use_sim_time:=true'],name='rgbd_person_localizer',output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('gui',default_value='false'),
        DeclareLaunchArgument('subject_x',default_value='2.92'),DeclareLaunchArgument('subject_y',default_value='-0.42'),
        OpaqueFunction(function=setup)])
