"""Run role:=station locally at each arm, and role:=base once for the mobile robot."""
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue

from lab6_vision.files import stereo_files
from lab7_competition.course import Course, default_course
from lab7_competition.station_tags import detector_file, station_tag_parameters


def camera_nodes(name, st, camera_files, config, hardware_dir, detect):
    nodes = []
    tag_files = stereo_files(st, 'tag_params', config, relative_to=hardware_dir) if detect else None
    for side, file in camera_files.items():
        cam_frame = f'{name}_camera_{side}'
        base = f'stereo/{side}/'
        nodes.append(Node(package='v4l2_camera', executable='v4l2_camera_node', name=side+'_camera',
                          parameters=[{'video_device':st[side+'_device'], 'image_size':[1280,720],
                                       'pixel_format':'YUYV', 'time_per_frame':[1,30],
                                       'camera_frame_id':cam_frame, 'camera_info_url':file.as_uri()}],
                          remappings=[('image_raw',base+'image_raw'),('camera_info',base+'camera_info')]))
        if detect:
            tag_params = station_tag_parameters(tag_files[side], name, side, int(st['tag_id']), st['tag_size_m'])
            nodes.extend([
                Node(package='image_proc',executable='rectify_node',name=side+'_rectify',
                     remappings=[('image',base+'image_raw'),('camera_info',base+'camera_info'),('image_rect',base+'image_rect')]),
                Node(package='apriltag_ros',executable='apriltag_node',name=side+'_apriltag',
                     parameters=[detector_file(tag_params)],
                     remappings=[('image_rect',base+'image_rect'),('camera_info',base+'camera_info'),
                                 ('detections',base+'detections')])])
    return nodes


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    def flag(name):
        return arg(name).lower()=='true'
    share=Path(get_package_share_directory('lab7_competition'))
    base_only = flag('base_only')
    if base_only and arg('role') != 'base':
        raise ValueError('base_only requires role:=base')
    course=Course(arg('config'), base_only=base_only)
    motion=flag('enable_motion')
    if flag('record_tags') and (motion or arg('role') != 'station'):
        raise ValueError('Table recording requires a stationary camera-only launch')
    cfg=course.mobile
    if arg('role')=='base':
        nodes = [
            Node(package='lab7_competition',executable='avoidance',name='obstacle_avoidance',
                 output='screen',parameters=[str(share/'config/avoidance.yaml'),{
                     'bumper_topic':cfg['bumper_topic'],'stop_only':bool(base_only and cfg.get('straight_test'))}]),
            Node(package='lab7_competition',executable='drive_mux',name='drive_mux',output='screen',
                 remappings=[('/cmd_vel',cfg['cmd_vel_topic'])],parameters=[{
                     'enable_motion':motion,'source_topics':['/obstacle_avoidance/cmd_vel','/lab7/drive'],
                     'source_priorities':[100,10],'source_timeouts_ms':[250,200],
                     'require_avoidance_heartbeat':True,'max_forward_speed_m_s':float(cfg['max_linear_m_s']),
                     'max_turn_speed_rad_s':float(cfg['max_angular_rad_s'])}]),
            Node(package='lab7_competition',executable='race',output='screen',parameters=[{
                'course':str(course.path),'enable_motion':motion,'base_only':base_only}])]
        if not base_only and cfg['receipt_mode']=='sensor' and cfg.get('receipt_camera'):
            nodes.append(Node(package='lab7_competition',executable='receipt_camera',
                              output='screen',parameters=[{'course':str(course.path)}]))
        return nodes
    name=arg('station')
    if name not in course.stations:
        raise ValueError(f'Unknown station {name}: choose from {course.order}')
    st=course.stations[name]
    ns=f'/lab7/{name}'
    if flag('record_tags'):
        if st['target_mode'] != 'stereo':
            raise ValueError(f'{name}: recording requires target_mode: stereo')
        files = stereo_files(st, 'yaml', share/'config', relative_to=course.hardware_dir)
        cameras = camera_nodes(name, st, files, share/'config', course.hardware_dir, True)
        return [GroupAction([PushRosNamespace(ns), *cameras])]
    nodes=[]
    if flag('start_driver'):
        if not st['robot_ip']:
            raise ValueError(f'Fill stations.{name}.robot_ip in the course file')
        driver=Path(get_package_share_directory('xarm_api'))/'launch/_robot_driver.launch.py'
        nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(driver)),
                     launch_arguments={'robot_ip':str(st['robot_ip']),'dof':'6','robot_type':'lite',
                     'hw_ns':'ufactory','add_gripper':'false','add_vacuum_gripper':'true',
                     'extra_robot_api_params_path':str(share/'config/vacuum_services.yaml')}.items()))
    if motion and flag('prepare_driver'):
        nodes.append(Node(package='lab7_competition',executable='arm_ready',output='screen'))
    if flag('start_fk'):
        nodes.append(Node(package='lab6_fk',executable='compute_fk',name='forward_kinematics',
                          remappings=[('/compute_fk',ns+'/compute_fk')],output='screen'))
    list_keys=('base_from_tag_xyz_m','base_from_tag_quat_xyzw','tcp_rpy_rad',
               'workspace_min_m','workspace_max_m','observation_tcp_m')
    # These strings are intentionally parsed by the original Lab 6 action server.
    typed=lambda x:ParameterValue(str(x),value_type=str)
    params={k:typed(json.dumps(st[k])) for k in list_keys}
    if st['stage_at_start']:
        params['park_between_drops'] = st.get('park_between_drops', True)
        params['stage_until_docked'] = st.get('stage_until_docked', False)
        params['stack_release_gap_m'] = float(st['stack_release_gap_m'])
        for key in ('stack_base_m', 'pick_region_m', 'chute_tcp_m'):
            params[key] = typed(json.dumps(st[key]))
    for key in ('grasp_tcp_z_m','cube_height_m','table_z_m','press_m','camera_z_bias_m',
                'max_cube_height_m','hold_s','gripper_settle_s','approach_dz_m','travel_speed_mm_s','descent_speed_mm_s'):
        params[key]=float(st[key])
    params.update(base_frame=name+'_base',tag_frame=name+'_tag_left',enable_motion=motion,
                  place_z_mode='chute_tcp',require_dock_lease=True,verify_place=False,
                  grasp_z_source=st['grasp_z_source'],grasp_offset_z_m=typed('0.0'),
                  travel_z_m=typed(st['travel_z_m']),cube_detection_topic='stereo/cube_detection',
                  arm_ns=ns+'/ufactory',log_dir='~/lab7_runs/'+name)
    nodes.append(Node(package='lab6_pick_place',executable='pick_place_server',output='screen',parameters=[params]))
    if st['target_mode']=='stereo':
        from lab7_competition.table_memory import saved_pair
        camera_files = stereo_files(st, 'yaml', share/'config', relative_to=course.hardware_dir)
        memory = saved_pair(name, st, camera_files, share/'config', course.hardware_dir)
        if flag('start_cameras'):
            nodes.extend(camera_nodes(name, st, camera_files, share/'config', course.hardware_dir, memory is None))
        nodes.append(Node(package='lab7_competition',executable='table_vision',output='screen',parameters=[{
            'course':str(course.path),'station':name,'left_yaml':str(camera_files['left']),
            'right_yaml':str(camera_files['right'])}]))
    return [GroupAction([PushRosNamespace(ns),*nodes])]


def generate_launch_description():
    share=Path(get_package_share_directory('lab7_competition'))
    flags={'enable_motion':'false','base_only':'false','start_driver':'true','prepare_driver':'true','start_cameras':'true','start_fk':'false'}
    flags['record_tags'] = 'false'
    args=[DeclareLaunchArgument(k,default_value=v,choices=['true','false']) for k,v in flags.items()]
    return LaunchDescription([
        DeclareLaunchArgument('role',default_value='base',choices=['base','station']),
        DeclareLaunchArgument('station',default_value='a'),
        DeclareLaunchArgument('config',default_value=str(default_course(share/'config/course.yaml'))),
        *args,OpaqueFunction(function=setup)])
