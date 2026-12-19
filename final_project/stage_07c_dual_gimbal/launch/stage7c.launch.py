"""Select the head camera by default, or enable the separately actuated chassis imager."""
import importlib.util
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration

STAGE = Path(__file__).resolve().parents[1]


def setup(context):
    mode = LaunchConfiguration('camera_mode').perform(context)
    display = {key: LaunchConfiguration(key).perform(context) for key in ('gui', 'rviz')}
    spec = importlib.util.spec_from_file_location('stage7b', STAGE.parent/'stage_07b_memory_orbit/launch/stage7b.launch.py')
    orbit = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(orbit)
    if mode == 'head':
        return [orbit.include(STAGE.parent/'stage_06c_tracking_optimization/launch/stage6c.launch.py', display)]
    if mode != 'dual_gimbal':
        raise ValueError('camera_mode must be head or dual_gimbal')
    options = {
        'sensor_extension': str(STAGE/'description/camera_gimbal.xacro'),
        'control_extension': str(STAGE/'description/control_joints.xacro'),
        'controller_config_extension': str(STAGE/'config/controllers.yaml'),
    }
    actions = orbit.memory_actions(display, options, ('lighting_dual_gimbal', 'coordinator'))
    actions.append(ExecuteProcess(
        cmd=['/usr/bin/python3', '-s', '-m', 'lighting_dual_gimbal.camera_servo',
             '--ros-args', '-p', 'use_sim_time:=true'], name='camera_servo', output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('camera_mode', default_value='head'),
                              DeclareLaunchArgument('gui', default_value='false'),
                              DeclareLaunchArgument('rviz', default_value='false'),
                              OpaqueFunction(function=setup)])
