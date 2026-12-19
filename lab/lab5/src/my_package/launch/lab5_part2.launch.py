"""Lab 5 single launch: camera (optional), AprilTag (optional), localization,
route, light obstacle avoidance, and velocity multiplexer.

Default is DRY RUN. Camera is commonly run separately from Pi; if camera is
plugged into the workstation, pass start_camera:=true.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def check_maze_map(context):
    if LaunchConfiguration('experiment').perform(context) == 'maze':
        import yaml
        from my_package.lab5_math import matrix_from_pose
        path = LaunchConfiguration('maze_vision_config').perform(context)
        with open(path) as stream:
            values = yaml.safe_load(stream)['vision_pose_estimator']['ros__parameters']
        for key in ('robot_camera_pose', 'tag1_world_pose', 'tag2_world_pose'):
            matrix_from_pose(values[key])


def generate_launch_description():
    share=get_package_share_directory('my_package')
    config=lambda name:os.path.join(share,'config',name)
    start_camera=LaunchConfiguration('start_camera')
    start_perception=LaunchConfiguration('start_perception')
    experiment = LaunchConfiguration('experiment')
    maze_only = IfCondition(PythonExpression(["'", experiment, "' == 'maze'"]))
    default_x = PythonExpression(["'0.20' if '", experiment, "' == 'part22' else '0.0'"])
    motion = LaunchConfiguration('allow_motion')
    auto = PythonExpression(["'", experiment, "' == 'part22' and '", motion, "'.lower() in ('true','1')"])
    driving = IfCondition(PythonExpression(["'", experiment, "' == 'maze' or ", auto]))
    record = LaunchConfiguration('record_data')
    goal_params = {name: ParameterValue(LaunchConfiguration(name), value_type=float)
                   for name in ('target_x', 'target_y', 'target_yaw_deg')}
    recorder = Node(package='my_package', executable='lab5_recorder', name='lab5_recorder',
                    condition=IfCondition(PythonExpression([auto, " or '", record, "'.lower() in ('true','1')"])),
                    output='screen', parameters=[{
                        **goal_params, 'experiment': ParameterValue(experiment, value_type=str),
                        'output_dir': ParameterValue(LaunchConfiguration('output_dir'), value_type=str),
                        'trial_label': ParameterValue(LaunchConfiguration('trial_label'), value_type=str),
                        'test_tag_pose': LaunchConfiguration('test_tag_pose'),
                        'test_calibration': ParameterValue(LaunchConfiguration('test_calibration'), value_type=str),
                        'maze_vision_config': ParameterValue(LaunchConfiguration('maze_vision_config'), value_type=str),
                        'auto_goal': ParameterValue(auto, value_type=bool),
                    }])
    return LaunchDescription([
        DeclareLaunchArgument('experiment', default_value='maze', choices=['part21', 'part22', 'maze'],
                              description='part21 records; part22 drives one visual-feedback goal; maze runs the route.'),
        DeclareLaunchArgument('record_data', default_value='true'),
        DeclareLaunchArgument('output_dir', default_value='~/lab5_runs'),
        DeclareLaunchArgument('trial_label', default_value=''),
        DeclareLaunchArgument('target_x', default_value=default_x),
        DeclareLaunchArgument('target_y', default_value='0.0'),
        DeclareLaunchArgument('target_yaw_deg', default_value='0.0'),
        DeclareLaunchArgument('maze_vision_config', default_value=config('lab5_vision.yaml'),
                              description='ROS parameter file containing the maze camera and tag world poses.'),
        DeclareLaunchArgument('test_calibration', default_value='', description='Part 2.1/2.2 joint calibration result.yaml'),
        DeclareLaunchArgument('test_tag_pose', default_value='[1.0, 0.0, 0.08, 0.5, -0.5, -0.5, 0.5]',
                              description='Fixed test-world tag1 pose: x y z qx qy qz qw.'),
        DeclareLaunchArgument('allow_motion', default_value=PythonExpression(["'true' if '", experiment,
                              "' == 'part22' else 'false'"]), choices=['true', 'false'],
                              description='Defaults on for part22 only. Set false for manual recording.'),
        DeclareLaunchArgument('trial_timeout_s', default_value='90.0'),
        DeclareLaunchArgument('start_camera', default_value='false', description='Only true if the actual robot-mounted camera is accessible from this machine.'),
        DeclareLaunchArgument('start_perception', default_value='true', description='Launch image_proc and apriltag_ros here; false only if already running.'),
        DeclareLaunchArgument('camera_device', default_value='/dev/video4'),
        DeclareLaunchArgument('camera_info_url',default_value='file:///home/student/Desktop/student/src/my_package/calibrationdata/ost.yaml'),
        DeclareLaunchArgument('apriltag_params', default_value=config('lab5_apriltag_params.yaml')),

        OpaqueFunction(function=check_maze_map),
        Node(package='v4l2_camera',executable='v4l2_camera_node', name='v4l2_camera',
             parameters=[{'video_device': LaunchConfiguration('camera_device'),
                          'image_size': [1280,720], 'pixel_format':'YUYV',
                          'frame_rate':30.0,'camera_frame_id':'camera',
                          'camera_info_url':LaunchConfiguration('camera_info_url')}],
             remappings=[('image_raw','/camera/image_raw'), ('camera_info','/camera/camera_info')],
             output='screen',condition=IfCondition(start_camera)),
        Node(package='image_proc',executable='image_proc',name='image_proc',
             remappings=[('image','/camera/image_raw'),('camera_info','/camera/camera_info'),
                         ('image_rect','/camera/image_rect')],
             output='screen',condition=IfCondition(start_perception)),
        Node(package='apriltag_ros',executable='apriltag_node',name='apriltag',
             parameters=[LaunchConfiguration('apriltag_params')],
             remappings=[('image_rect','/camera/image_rect'),('camera_info','/camera/camera_info')],
             output='screen',condition=IfCondition(start_perception)),

        Node(package='my_package',executable='vision_pose_estimator',name='vision_pose_estimator', condition=maze_only,
             parameters=[LaunchConfiguration('maze_vision_config')],output='screen'),
        Node(package='my_package',executable='lab5_route_controller',name='lab5_route_controller', condition=maze_only,
             parameters=[config('lab5_route.yaml'),{
                 'enable_motion':ParameterValue(LaunchConfiguration('allow_motion'),value_type=bool)}],
             output='screen'),
        Node(package='my_package',executable='obstacle_avoidance_light',name='obstacle_avoidance', condition=driving,
             parameters=[config('lab5_avoidance_light.yaml')],output='screen'),
        Node(package='my_package',executable='lab5_safe_mux',name='vel_mux', condition=maze_only,
             parameters=[config('lab5_mux.yaml'),{
                 'enable_motion':ParameterValue(LaunchConfiguration('allow_motion'),value_type=bool)}],output='screen'),
        Node(package='my_package', executable='lab5_single_goal', name='lab5_single_goal',
             condition=IfCondition(auto), output='screen',
             parameters=[{**goal_params, 'trial_timeout_s': ParameterValue(
                 LaunchConfiguration('trial_timeout_s'), value_type=float)}]),
        # Bench trials wait for obstructions to clear. Only the trial controller
        # feeds this watchdog mux; the bumper heartbeat must also be fresh.
        Node(package='my_package', executable='vel_mux', name='part22_vel_mux',
             condition=IfCondition(auto), output='screen', parameters=[{
                 'source_topics': ['/lab5/part22/cmd_vel'], 'source_priorities': [50],
                 'source_timeouts_ms': [150], 'require_avoidance_heartbeat': True,
                 'max_forward_speed_m_s': 0.08, 'max_turn_speed_rad_s': 0.35,
             }]),
        RegisterEventHandler(OnProcessExit(target_action=recorder,
            on_exit=[Shutdown(reason='Part 2.2 recorder exited')]), condition=IfCondition(auto)),
        recorder,
    ])
