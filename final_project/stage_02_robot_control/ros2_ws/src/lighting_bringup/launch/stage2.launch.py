from pathlib import Path
import os
import tempfile
import yaml
import xacro
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def setup(context):
    share=lambda name:Path(get_package_share_directory(name))
    robot_cfg=yaml.safe_load((share('lighting_description')/'config/robot.yaml').read_text())
    controllers=yaml.safe_load((share('lighting_control')/'config/controllers.yaml').read_text())
    extra_names = []
    extension = LaunchConfiguration('controller_config_extension').perform(context)
    if extension:
        extra = yaml.safe_load(Path(extension).read_text())
        types = extra.pop('controller_manager')['ros__parameters']
        if set(types) != set(extra) or set(types).intersection(controllers):
            raise ValueError('Controller extension must define new controllers and their parameters')
        controllers['controller_manager']['ros__parameters'].update(types)
        controllers.update(extra)
        extra_names = list(types)
    for key in ['wheel_radius','wheel_separation']:
        controllers['base_controller']['ros__parameters'][key]=robot_cfg[key]
    with tempfile.NamedTemporaryFile(mode='w',suffix='.yaml',prefix='lighting_controllers_',delete=False) as file:
        yaml.safe_dump(controllers,file);control_path=file.name
    mappings={'controllers_file':control_path}
    mappings.update({key:LaunchConfiguration(key).perform(context) for key in ('camera_width','camera_height','camera_hfov','camera_rate','sensor_extension','control_extension')})
    description=xacro.process_file(str(share('lighting_description')/'urdf/robot.urdf.xacro'),mappings=mappings).toxml()
    gui=LaunchConfiguration('gui').perform(context).lower()=='true'
    show_rviz=LaunchConfiguration('rviz').perform(context).lower()=='true'
    compat_gui=os.environ.get('LIGHTING_COMPAT_GUI')=='1'
    sim_cmd=['ign','gazebo','--render-engine',LaunchConfiguration('server_render_engine').perform(context),'-r','-v','3',LaunchConfiguration('world').perform(context)]
    if not gui or compat_gui:sim_cmd.insert(2,'-s')
    plugin_paths=os.pathsep.join(filter(None,[str(Path(get_package_prefix('gz_ros2_control'))/'lib'),os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH','')]))
    server_env={'MESA_D3D12_DEFAULT_ADAPTER_NAME':'NVIDIA','QT_QPA_PLATFORM':'xcb','IGN_GAZEBO_SYSTEM_PLUGIN_PATH':plugin_paths}
    if compat_gui:
        # Physics/camera stay on the host NVIDIA renderer; only viewers use Xephyr.
        server_env.update({'DISPLAY':os.environ['LIGHTING_HOST_DISPLAY'],
                           'XAUTHORITY':os.environ.get('LIGHTING_HOST_XAUTHORITY',''),
                           'LIBGL_ALWAYS_SOFTWARE':'0'})
    if LaunchConfiguration('server_software_rendering').perform(context).lower() == 'true':
        # Optional for GPU LiDAR on WSL drivers which return a constant near
        # range with hardware Ogre 1. Older stages retain their renderer.
        server_env.update({'LIBGL_ALWAYS_SOFTWARE':'1','LP_NUM_THREADS':'4'})
    sim=ExecuteProcess(cmd=sim_cmd,output='screen',additional_env=server_env)
    state=Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{'robot_description':ParameterValue(description,value_type=str),'use_sim_time':True}],output='screen')
    bridge=Node(package='ros_gz_bridge',executable='parameter_bridge',parameters=[{'config_file':str(share('lighting_sim')/'config/bridge.yaml')}],output='screen')
    spawn=Node(package='ros_gz_sim',executable='create',arguments=['-world',LaunchConfiguration('world_name').perform(context),'-name','lighting_robot','-topic','robot_description','-z',str(robot_cfg['base_height']+.015)],output='screen')
    broadcaster=Node(package='controller_manager',executable='spawner',arguments=['joint_state_broadcaster','--controller-manager-timeout','60'],output='screen')
    controllers_node=Node(package='controller_manager',executable='spawner',arguments=['base_controller','mast_controller',*extra_names,'--controller-manager-timeout','60'],output='screen')
    def after_success(next_actions):
        return lambda event,context:next_actions if event.returncode==0 else [EmitEvent(event=Shutdown(reason='Stage 2 startup failed; inspect process output.'))]
    actions=[RegisterEventHandler(OnProcessExit(target_action=spawn,on_exit=after_success([broadcaster]))),
             RegisterEventHandler(OnProcessExit(target_action=broadcaster,on_exit=after_success([controllers_node]))),
             RegisterEventHandler(OnProcessExit(target_action=controllers_node,on_exit=after_success([]))),
             RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda context:Path(control_path).unlink(missing_ok=True))])),
             sim,state,bridge,spawn,Node(package='lighting_control',executable='command_guard',output='screen',
                 remappings=[('/mast_controller/joint_trajectory',LaunchConfiguration('mast_hold_topic')),
                             ('/teleop/cmd_vel',LaunchConfiguration('base_input_topic'))])]
    if compat_gui and gui:
        # Xephyr provides Mesa software OpenGL 4.5. Ogre 2 avoids the Ogre 1
        # viewport flicker here; the NVIDIA camera server still uses Ogre 1.
        viewer=ExecuteProcess(cmd=['ign','gazebo','-g','--render-engine','ogre2'],output='screen')
        actions.extend([RegisterEventHandler(OnProcessExit(target_action=viewer,on_exit=[EmitEvent(event=Shutdown(reason='Gazebo viewer closed.'))])),viewer])
    if show_rviz:
        actions.append(Node(package='rviz2',executable='rviz2',arguments=['-d',LaunchConfiguration('rviz_config').perform(context)],parameters=[{'use_sim_time':True}],additional_env={'MESA_D3D12_DEFAULT_ADAPTER_NAME':'NVIDIA','QT_QPA_PLATFORM':'xcb'}))
    return actions

def generate_launch_description():
    defaults={'gui':'true','rviz':'true',
              'world':str(Path(get_package_share_directory('lighting_sim'))/'worlds/stage2.sdf'),
              'world_name':'stage2',
              'rviz_config':str(Path(get_package_share_directory('lighting_bringup'))/'rviz/stage2.rviz'),
              'camera_width':'320','camera_height':'240','camera_hfov':'1.05','camera_rate':'10',
              'mast_hold_topic':'/mast_controller/joint_trajectory',
              'base_input_topic':'/teleop/cmd_vel', 'sensor_extension':'',
              'control_extension':'', 'controller_config_extension':'',
              'server_software_rendering':'false', 'server_render_engine':'ogre'}
    return LaunchDescription([DeclareLaunchArgument(key,default_value=value) for key,value in defaults.items()]+[OpaqueFunction(function=setup)])
