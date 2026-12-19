"""Keep the original head-camera system as default. The base-camera lap is opt-in."""
import os
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,ExecuteProcess,IncludeLaunchDescription,OpaqueFunction,SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from lighting_base_camera.perception import camera_nodes


def setup(context):
    stage=Path(__file__).resolve().parents[1]
    project=stage.parent
    mode=LaunchConfiguration('camera_mode').perform(context)
    display={k:LaunchConfiguration(k).perform(context) for k in ('gui','rviz')}
    if mode=='head':
        return [include(project/'stage_06c_tracking_optimization/launch/stage6c.launch.py',display)]
    if mode!='base_memory': raise ValueError('camera_mode must be head or base_memory')
    return memory_actions(display)


def include(path,args):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),launch_arguments=args.items())


def memory_actions(display, robot_options=None, coordinator=('lighting_memory_orbit','controller')):
    """Share the single-tag room, perception, localization and lamp control with 7C."""
    stage=Path(__file__).resolve().parents[1]
    project=stage.parent
    def share(name): return Path(get_package_share_directory(name))
    lidar=share('lighting_lidar')
    track=share('lighting_tracking_bringup')
    cfg=yaml.safe_load((track/'config/stage3.yaml').read_text())
    head=cfg['camera']
    fixed=yaml.safe_load((project/'stage_07a_base_camera/config/base_camera.yaml').read_text())['camera']
    aim_config=str(share('lighting_aim_bringup')/'config/stage4.yaml')
    def node(package,executable,config=None,**kwargs):
        return Node(package=package,executable=executable,output='screen',parameters=[*([config] if config else []),
                    {'use_sim_time':True,**kwargs.pop('params',{})}],**kwargs)
    def module(package,executable,*params):
        return ExecuteProcess(cmd=['/usr/bin/python3','-s','-m',package+'.'+executable,'--ros-args','-p','use_sim_time:=true',*params],
                              output='screen',name=executable)
    args=dict(display,world=str(stage/'worlds/room.sdf'),world_name='orbit_room',server_software_rendering='true',
              server_render_engine='ogre2',sensor_extension=str(stage/'description/base_and_lidar.xacro'),
              rviz_config=str(share('lighting_aim_bringup')/'rviz/stage4.rviz'),mast_hold_topic='/mast/safety_hold',
              base_input_topic='/base/safe_cmd_vel',camera_width=str(head['width']),camera_height=str(head['height']),
              camera_hfov=str(head['horizontal_fov']),camera_rate=str(head['rate']))
    args.update(robot_options or {})
    models=os.pathsep.join(filter(None,[str(track/'models'),os.environ.get('IGN_GAZEBO_RESOURCE_PATH')]))
    return [SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH',models),
            include(share('lighting_bringup')/'launch/stage2.launch.py',args),
            node('ros_gz_bridge','parameter_bridge',name='orbit_camera_bridge',
                 arguments=[t+'@sensor_msgs/msg/Image[ignition.msgs.Image' for t in ('/base_camera/image_raw','/orbit360/scene')]),
            *camera_nodes('base_camera','/base_camera/image_raw','base_camera_optical_frame',fixed,cfg['tag'],cfg['tracking'],control_source=True),
            *camera_nodes('head_camera','/camera/image_raw',head['optical_frame'],head,cfg['tag'],cfg['tracking'],control_source=False),
            node('ros_gz_bridge','parameter_bridge',name='lidar_bridge',params={'config_file':str(lidar/'config/bridge.yaml')}),
            node('lighting_lidar','scan_adapter'),
            node('lighting_obstacle_guard','obstacle_guard',str(share('lighting_navigation_bringup')/'config/protection.yaml')),
            node('lighting_aim_control','aim_controller',aim_config,params={'control_rate':50.},
                 remappings=[('/target/status','/orbit360/reference'),('/aim/command','/aim/reference')]),
            node('lighting_mast_manager','mast_manager',aim_config,params={'auto_start':True,'trajectory_horizon':.05}),
            module('lighting_tracking_optimization','compensator_node','--params-file',str(project/'stage_06c_tracking_optimization/config/tracking.yaml')),
            module('lighting_memory_orbit','localizer'), module(*coordinator)]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('camera_mode',default_value='head'),
                              DeclareLaunchArgument('gui',default_value='false'),DeclareLaunchArgument('rviz',default_value='false'),
                              OpaqueFunction(function=setup)])
