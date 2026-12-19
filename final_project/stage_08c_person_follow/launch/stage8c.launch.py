import importlib.util
from pathlib import Path
import tempfile
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,ExecuteProcess,OpaqueFunction,RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from lighting_person_follow.config import STAGE
from lighting_person_follow.world import make_world
from lighting_person_follow.walk import CHANNELS,DURATION


def setup(context,localizer_module='lighting_person_rgbd.localizer',world_builder=make_world):
    route=LaunchConfiguration('walk').perform(context)
    auto=LaunchConfiguration('auto_walk').perform(context).lower()
    if route not in DURATION or auto not in ('true','false'):
        raise ValueError('Use walk:=straight|turn and auto_walk:=true|false')
    meshes=tempfile.TemporaryDirectory(prefix='lighting_8c_gait_')
    try:
        world=world_builder(Path(meshes.name))
        script=STAGE.parent/'stage_08b_person_rgbd/launch/stage8b.launch.py'
        spec=importlib.util.spec_from_file_location('stage8b_launch',script)
        shared=importlib.util.module_from_spec(spec)
        spec.loader.exec_module(shared)
        actions=shared.rgbd_simulation(context,world,'lighting_person_follow.follower',localizer_module=localizer_module,
            extra_bridges=[f'/person_fixture/{k}@std_msgs/msg/Float64]ignition.msgs.Double' for k in CHANNELS])
    except BaseException:
        meshes.cleanup()
        raise
    actions.append(RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda context:meshes.cleanup())])))
    actions.append(ExecuteProcess(cmd=['/usr/bin/python3','-s','-m','lighting_person_follow.fixture','--ros-args',
        '-p','use_sim_time:=true','-p','route:='+route,'-p','auto_walk:='+auto],name='walking_fixture',output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('gui',default_value='false'),
        DeclareLaunchArgument('walk',default_value='straight'),DeclareLaunchArgument('auto_walk',default_value='true'),
        OpaqueFunction(function=setup)])
