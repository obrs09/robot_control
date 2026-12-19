#!/usr/bin/env python3
"""Lab 6 - everything in one launch.

Starts:
  1. Lite 6 driver (xarm_api lite6_driver.launch.py)
  2. After `enable_delay` s: clean_error, motion_enable, set_mode 0, set_state 0 (gripper is NOT opened here)
  3. Week 1 FK service  (/compute_fk, lab6_fk)             [start_fk:=true]
  4. Week 2 stereo cameras + AprilTag + cube detector + /pick_place_cube action
     (lab6_stereo.launch.py next to this file: the Lab 2 stereo pipeline + action server)

Run (tag UNCOVERED at launch, cube beside the tag, Manual Mode OFF in Studio):
  source /opt/ros/humble/setup.bash
  source ~/Desktop/student/install/setup.bash
  source ~/Documents/Lab6_ROS2_Service/install/setup.bash     # for /compute_fk
  ros2 launch ~/Desktop/lab6_all.launch.py

Then pick the cube:
  ros2 action send_goal --feedback /pick_place_cube lab6_pick_place/action/PickPlace \
   "{use_latest_detection: true, dry_run: false, place_point: {header: {frame_id: tag_left}, point: {x: 0.10, y: 0.07, z: 0.0049}}}"
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = {
    'robot_ip': '198.51.100.23',
    'start_driver': 'true',
    'start_fk': 'true',
    'enable_delay': '8.0',
    # Week 2 calibration (measured in lab)
    'base_from_tag_xyz_m': '[0.1818, 0.2365, -0.005]',
    'base_from_tag_quat_xyzw': '[0.0, 0.0, 0.99915, 0.04124]',
    'tcp_rpy_rad': '[3.1416, 0.0, 1.5708]',
    'grasp_offset_z_m': '0.0',      # suction height is set by grasp_tcp_z_m in pick_place_server
    'travel_z_m': '0.15',          # lift the cube to 15 cm
    'workspace_min_m': '[-0.05, -0.15, -0.004]',
    'workspace_max_m': '[0.40, 0.42, 0.25]',
    'enable_motion': 'true',
    'verify_place': 'true',
    'detector_package': 'lab6_pick_place',   # or cube_detector (Lab 2 copy) if it publishes /stereo/cube_detection
}

ENABLE_CMDS = ' && '.join([
    'ros2 service call /ufactory/clean_error xarm_msgs/srv/Call',
    'ros2 service call /ufactory/motion_enable xarm_msgs/srv/SetInt16ById "{id: 8, data: 1}"',
    'ros2 service call /ufactory/set_mode xarm_msgs/srv/SetInt16 "{data: 0}"',
    'ros2 service call /ufactory/set_state xarm_msgs/srv/SetInt16 "{data: 0}"',
    'echo "=== Lite 6 enabled (mode 0, state 0) ==="',
])


def generate_launch_description():
    cfg = {k: LaunchConfiguration(k) for k in ARGS}

    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory('xarm_api') + '/launch/lite6_driver.launch.py'),
        launch_arguments={'robot_ip': cfg['robot_ip']}.items(),
        condition=IfCondition(cfg['start_driver']),
    )

    enable_robot = TimerAction(
        period=cfg['enable_delay'],
        actions=[ExecuteProcess(cmd=['bash', '-c', ENABLE_CMDS], output='screen')],
        condition=IfCondition(cfg['start_driver']),
    )

    fk_service = Node(package='lab6_fk', executable='compute_fk', output='screen',
                      condition=IfCondition(cfg['start_fk']))

    week2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
#            str(Path(__file__).resolve().parent / 'lab6_stereo.launch.py')
            '/home/student/Desktop/student/install/my_package/share/my_package/launch/stereo_lab2.launch.py'),
        launch_arguments={
            'base_from_tag_xyz_m': cfg['base_from_tag_xyz_m'],
            'base_from_tag_quat_xyzw': cfg['base_from_tag_quat_xyzw'],
            'tcp_rpy_rad': cfg['tcp_rpy_rad'],
            'grasp_offset_z_m': cfg['grasp_offset_z_m'],
            'travel_z_m': cfg['travel_z_m'],
            'workspace_min_m': cfg['workspace_min_m'],
            'workspace_max_m': cfg['workspace_max_m'],
            'arm_ns': '/ufactory',
            'enable_motion': cfg['enable_motion'],
            'verify_place': cfg['verify_place'],
            'detector_package': cfg['detector_package'],
        }.items(),
    )

    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v) for k, v in ARGS.items()],
        driver,
        enable_robot,
        fk_service,
        week2,
    ])
