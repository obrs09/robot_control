"""Lab 4 one-command launch for Create 2, bumper or six IR light sensors.

On the Ubuntu GUI machine (driver separately running via SSH on Raspberry Pi):
    ros2 launch my_package lab4_system.launch.py avoidance_mode:=bumper
    ros2 launch my_package lab4_system.launch.py avoidance_mode:=light

Optional:
    use_feedback:=true|false   start Lab 3 goal controller (defaults false)
    use_teleop:=true|false     keyboard in an xterm (defaults true)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('my_package')
    mux_config = os.path.join(share, 'config', 'vel_mux.yaml')
    bumper_config = os.path.join(share, 'config', 'avoidance.yaml')
    light_config = os.path.join(share, 'config', 'avoidance_light.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('avoidance_mode', default_value='bumper',
                              choices=['bumper', 'light'],
                              description='Select bumper or light sensor avoidance'),
        DeclareLaunchArgument('use_teleop', default_value='true'),
        # Defaults to false so testing never automatically drives to Lab 3 goals.
        DeclareLaunchArgument('use_feedback', default_value='false'),

        Node(package='my_package', executable='obstacle_avoidance',
             name='obstacle_avoidance', output='screen',
             parameters=[bumper_config],
             condition=IfCondition(PythonExpression([
                 "'", LaunchConfiguration('avoidance_mode'), "' == 'bumper'"]))),
        Node(package='my_package', executable='obstacle_avoidance_light',
             name='obstacle_avoidance', output='screen',
             parameters=[light_config],
             condition=IfCondition(PythonExpression([
                 "'", LaunchConfiguration('avoidance_mode'), "' == 'light'"]))),

        # Lab 3 code stays unchanged; only its /cmd_vel topic is remapped.
        Node(package='my_package', executable='dead_reckoning',
             name='feedback_wheelodom', output='screen',
             remappings=[('/cmd_vel', '/feedback/cmd_vel')],
             condition=IfCondition(LaunchConfiguration('use_feedback'))),

        # Sole owner of actual /cmd_vel.
        Node(package='my_package', executable='vel_mux', name='vel_mux',
             parameters=[mux_config], output='screen'),

        # GUI workstation only. Keypresses go to /teleop/cmd_vel.
        Node(package='teleop_twist_keyboard', executable='teleop_twist_keyboard',
             name='teleop', prefix='xterm -e', output='screen',
             remappings=[('cmd_vel', '/teleop/cmd_vel')],
             condition=IfCondition(LaunchConfiguration('use_teleop'))),
    ])
