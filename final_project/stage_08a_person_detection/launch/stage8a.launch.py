"""An isolated RGB detection experiment built on the actual 7C robot and sensors."""
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from lighting_person_detection.config import CAMERA, ROOT, STAGE
from lighting_person_detection.world import create_world


def setup(context):
    sensor = ROOT/'stage_07c_dual_gimbal/description/camera_gimbal.xacro'
    return person_simulation(context, create_world(), sensor, 'lighting_person_detection.course')


def person_simulation(context, world, sensor, course_module, rgb_topic='/base_camera/image_raw', extra_bridges=(), extra_remaps=(), imager=CAMERA):
    shared = ROOT/'stage_07c_dual_gimbal'
    share = lambda name: Path(get_package_share_directory(name))
    lidar = share('lighting_lidar')
    args = dict(gui=LaunchConfiguration('gui').perform(context), rviz='false',
        world=str(world), world_name='orbit_room', server_software_rendering='true', server_render_engine='ogre2',
        sensor_extension=str(sensor), control_extension=str(shared/'description/control_joints.xacro'),
        controller_config_extension=str(shared/'config/controllers.yaml'), mast_hold_topic='/mast/safety_hold',
        base_input_topic='/base/safe_cmd_vel')
    def node(package, executable, config=None, **kwargs):
        return Node(package=package, executable=executable, output='screen',
                    parameters=([config] if config else []) + [dict(use_sim_time=True, **kwargs.pop('params', {}))], **kwargs)
    def module(name):
        return ExecuteProcess(cmd=['/usr/bin/python3', '-s', '-m', name, '--ros-args', '-p', 'use_sim_time:=true'],
                              name=name.rsplit('.', 1)[-1], output='screen')
    models = os.pathsep.join(filter(None, [str(STAGE/'assets/gazebo'), os.environ.get('IGN_GAZEBO_RESOURCE_PATH')]))
    aim = str(share('lighting_aim_bringup')/'config/stage4.yaml')
    return [RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda context: world.unlink(missing_ok=True))])),
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', models),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share('lighting_bringup')/'launch/stage2.launch.py')),
                                 launch_arguments=args.items()),
        node('ros_gz_bridge', 'parameter_bridge', name='person_camera_and_fixture_bridge', arguments=[
            rgb_topic+'@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/orbit360/scene@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/model/participant/pose@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V',
            '/person_fixture/turn_rate@std_msgs/msg/Float64]ignition.msgs.Double', *extra_bridges],
             remappings=([(rgb_topic,'/base_camera/image_raw')] if rgb_topic!='/base_camera/image_raw' else [])+list(extra_remaps)),
        node('lighting_camera', 'camera_parameters', name='person_camera_calibration',
             params={k: imager[k] for k in ('width','height','horizontal_fov')} | {'optical_frame':'base_camera_optical_frame'},
             remappings=[('/camera/image_raw','/base_camera/image_raw'),('/vision/image','/base_camera/vision/image'),
                         ('/vision/camera_info','/base_camera/vision/camera_info')]),
        node('ros_gz_bridge', 'parameter_bridge', name='lidar_bridge', params={'config_file':str(lidar/'config/bridge.yaml')}),
        node('lighting_lidar','scan_adapter'),
        node('lighting_obstacle_guard','obstacle_guard', str(share('lighting_navigation_bringup')/'config/protection.yaml')),
        node('lighting_aim_control','aim_controller',aim,params={'control_rate':50.},
             remappings=[('/target/status','/orbit360/reference'),('/aim/command','/aim/reference')]),
        node('lighting_mast_manager','mast_manager',aim,params={'auto_start':True, 'trajectory_horizon':.05}),
        ExecuteProcess(cmd=['/usr/bin/python3','-s','-m','lighting_tracking_optimization.compensator_node','--ros-args',
            '--params-file',str(ROOT/'stage_06c_tracking_optimization/config/tracking.yaml')], output='screen'),
        module('lighting_memory_orbit.localizer'), module('lighting_dual_gimbal.camera_servo'),
        module(course_module), module('lighting_person_detection.detection_node')]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('gui', default_value='false'), OpaqueFunction(function=setup)])
