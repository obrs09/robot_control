"""Stage 7A. The base camera owns the target estimate; the lamp camera observes it."""
import os
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from lighting_base_camera.perception import camera_nodes


def generate_launch_description():
    stage=Path(__file__).resolve().parents[1]
    aim=Path(get_package_share_directory('lighting_aim_bringup'))
    tracking=Path(get_package_share_directory('lighting_tracking_bringup'))
    base=Path(get_package_share_directory('lighting_bringup'))
    cfg=yaml.safe_load((tracking/'config/stage3.yaml').read_text())
    head=cfg['camera']
    fixed=yaml.safe_load((stage/'config/base_camera.yaml').read_text())['camera']
    aim_yaml=str(aim/'config/stage4.yaml')
    predictor=str(stage.parent/'stage_06c_tracking_optimization/config/tracking.yaml')
    models=os.pathsep.join(filter(None,[str(tracking/'models'),os.environ.get('IGN_GAZEBO_RESOURCE_PATH')]))
    sim_args={'gui':LaunchConfiguration('gui'),'rviz':LaunchConfiguration('rviz'),
              'world':str(aim/'worlds/stage4.sdf'),'world_name':'stage4','rviz_config':str(aim/'rviz/stage4.rviz'),
              'mast_hold_topic':'/mast/safety_hold','base_input_topic':'/teleop/cmd_vel',
              'sensor_extension':str(stage/'description/base_camera.xacro'),'server_software_rendering':'true',
              'camera_width':str(head['width']),'camera_height':str(head['height']),
              'camera_hfov':str(head['horizontal_fov']),'camera_rate':str(head['rate'])}
    return LaunchDescription([
        DeclareLaunchArgument('gui',default_value='false'), DeclareLaunchArgument('rviz',default_value='false'),
        DeclareLaunchArgument('auto_start',default_value='true'),
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH',models),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(base/'launch/stage2.launch.py')),launch_arguments=sim_args.items()),
        Node(package='ros_gz_bridge',executable='parameter_bridge',name='base_camera_bridge',
             arguments=['/base_camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image'],output='screen'),
        *camera_nodes('base_camera','/base_camera/image_raw','base_camera_optical_frame',fixed,
                      cfg['tag'],cfg['tracking'],control_source=True),
        *camera_nodes('head_camera','/camera/image_raw',head['optical_frame'],head,
                      cfg['tag'],cfg['tracking'],control_source=False),
        Node(package='lighting_aim_control',executable='aim_controller',parameters=[aim_yaml,{'use_sim_time':True,'control_rate':50.}],
             remappings=[('/aim/command','/aim/reference')],output='screen'),
        ExecuteProcess(cmd=['/usr/bin/python3','-s','-m','lighting_tracking_optimization.compensator_node',
                            '--ros-args','--params-file',predictor],name='tracking_compensator',output='screen'),
        Node(package='lighting_mast_manager',executable='mast_manager',parameters=[aim_yaml,{'use_sim_time':True,
             'auto_start':ParameterValue(LaunchConfiguration('auto_start'),value_type=bool),'trajectory_horizon':.05}],output='screen'),
    ])
