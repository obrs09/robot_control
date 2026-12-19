import importlib.util
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,OpaqueFunction
from launch.substitutions import LaunchConfiguration
from lighting_person_detection.world import create_world
from lighting_rgbd_refinement.config import STAGE


def setup(context):
    mode=LaunchConfiguration('estimator').perform(context)
    modules={'baseline':'lighting_person_rgbd.localizer','optimized':'lighting_rgbd_refinement.localizer',
             'calibration':'lighting_rgbd_refinement.capture_node'}
    if mode not in modules: raise ValueError('estimator must be baseline, optimized or calibration')
    calibration=mode=='calibration'
    previous='stage_08b_person_rgbd/launch/stage8b.launch.py' if calibration else 'stage_08c_person_follow/launch/stage8c.launch.py'
    spec=importlib.util.spec_from_file_location('shared_human_simulation',STAGE.parent/previous)
    shared=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(shared)
    if calibration:
        # One stationary rotating participant. Position never enters the runtime estimator.
        return shared.rgbd_simulation(context,create_world((2.52,.24)),'lighting_person_rgbd.course',
                                      localizer_module=modules[mode])
    return shared.setup(context,localizer_module=modules[mode])


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('gui',default_value='false'),
        DeclareLaunchArgument('walk',default_value='straight'),DeclareLaunchArgument('auto_walk',default_value='true'),
        DeclareLaunchArgument('estimator',default_value='optimized'),OpaqueFunction(function=setup)])
