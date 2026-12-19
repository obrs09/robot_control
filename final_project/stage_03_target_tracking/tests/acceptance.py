"""Acceptance against Gazebo camera pixels and independent fixture ground truth."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import traceback
from collections import Counter
import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener
from cv_bridge import CvBridge
from lighting_tracking_interfaces.msg import TargetEstimate, TagDetectionArray
from lighting_tag_perception.geometry import pose_matrix, transform_matrix

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'artifacts'
OUT.mkdir(exist_ok=True)
os.environ['ROS_DOMAIN_ID'] = '81'
os.environ['IGN_PARTITION'] = 'lighting_stage3_acceptance_' + str(os.getpid())
result = {'checks': {}, 'measurements': {}}
processes, handles = [], []


def launch(name, arguments):
    handle = (OUT / (name + '.log')).open('w')
    handles.append(handle)
    process = subprocess.Popen(arguments, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
    processes.append(process)
    return process


def stop(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()


rclpy.init(args=[])
node = rclpy.create_node('stage3_acceptance')
node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
buffer = Buffer()
listener = TransformListener(buffer, node)
data = {'status': None, 'image': None, 'info': None, 'native_info': None,
        'debug': None, 'truth': None, 'detections': None, 'visible': None}
history = []
reason_history = []
pose_count = [0]


def assign(key):
    return lambda message: data.__setitem__(key, message)


def status(message):
    data['status'] = message
    reason_history.append(message.reason)
    if message.valid:
        history.append(message)


def truth(message):
    for transform in message.transforms:
        if transform.child_frame_id == 'lighting_robot':
            data['truth'] = transform.transform


retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(TargetEstimate, '/target/status', status, retained)
node.create_subscription(Bool, '/target/visible', lambda m: data.__setitem__('visible', m.data), retained)
node.create_subscription(Image, '/vision/image', assign('image'), qos_profile_sensor_data)
node.create_subscription(Image, '/tags/debug_image', assign('debug'), qos_profile_sensor_data)
node.create_subscription(CameraInfo, '/vision/camera_info', assign('info'), qos_profile_sensor_data)
node.create_subscription(CameraInfo, '/sim/camera_info', assign('native_info'), qos_profile_sensor_data)
node.create_subscription(TagDetectionArray, '/tags/detections', assign('detections'), 10)
node.create_subscription(TFMessage, '/sim/ground_truth', truth, qos_profile_sensor_data)
from geometry_msgs.msg import PoseStamped
node.create_subscription(PoseStamped, '/target/pose', lambda m: pose_count.__setitem__(0, pose_count[0]+1), 10)
cmd = node.create_publisher(Twist, '/teleop/cmd_vel', 10)


def pump(seconds, action=None):
    deadline, next_action = time.monotonic()+seconds, 0.
    while time.monotonic() < deadline:
        if action and time.monotonic() >= next_action:
            action()
            next_action = time.monotonic()+.05
        rclpy.spin_once(node, timeout_sec=.01)


def until(predicate, seconds=10):
    deadline = time.monotonic()+seconds
    while time.monotonic() < deadline:
        if predicate():
            return True
        rclpy.spin_once(node, timeout_sec=.03)
    return bool(predicate())


def check(name, condition, detail=None):
    result['checks'][name] = bool(condition)
    if detail is not None:
        result['measurements'][name] = detail
    print(name + ': ' + ('PASS' if condition else 'FAIL') + (f' {detail}' if detail is not None else ''), flush=True)
    if not condition:
        raise AssertionError(name)


def service(name, request_type, request):
    response = subprocess.run(['ign', 'service', '-s', '/world/stage3/'+name,
                               '--reqtype', 'ignition.msgs.'+request_type,
                               '--reptype', 'ignition.msgs.Boolean', '--timeout', '4000', '--req', request],
                              text=True, capture_output=True, timeout=7)
    if response.returncode or 'true' not in response.stdout:
        raise RuntimeError(f'{name}: {response.stdout} {response.stderr}')


target_position = [3., 0., 1.]
target_yaw = 0.


def place_target(x, y, z=1., yaw=0.):
    global target_position, target_yaw
    service('set_pose', 'Pose', f'name: "apriltag_target" position: {{x: {x} y: {y} z: {z}}} '
            f'orientation: {{z: {math.sin(yaw/2)} w: {math.cos(yaw/2)}}}')
    target_position, target_yaw = [x, y, z], yaw
    pump(1.2)


def measure(name, tolerance=.07):
    initial = len(history)
    check(name+'_tracking', until(lambda: len(history)-initial >= 8, 8))
    samples = history[initial:]
    world_base = transform_matrix(data['truth'])
    c, s = math.cos(target_yaw), math.sin(target_yaw)
    world_tag = np.eye(4)
    world_tag[:3, :3] = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]]) @ np.array([[0., 0., -1.], [-1., 0., 0.], [0., 1., 0.]])
    world_tag[:3, 3] = target_position
    expected = np.linalg.inv(world_base) @ world_tag
    errors, angles = [], []
    for sample in samples:
        measured = pose_matrix(sample.pose)
        errors.append(float(np.linalg.norm(measured[:3, 3]-expected[:3, 3])))
        delta = measured[:3, :3] @ expected[:3, :3].T
        angles.append(float(math.acos(np.clip((np.trace(delta)-1)/2, -1., 1.))))
    summary = {'mean_position_error_m': float(np.mean(errors)),
               'max_position_error_m': max(errors), 'mean_orientation_error_deg': float(np.degrees(np.mean(angles))),
               'expected_xyz_m': expected[:3, 3].tolist(),
               'measured_xyz_m': pose_matrix(samples[-1].pose)[:3, 3].tolist()}
    check(name+'_position', max(errors) < tolerance, summary)
    check(name+'_orientation', float(np.mean(angles)) < .35, summary['mean_orientation_error_deg'])
    check(name+'_frame', all(sample.header.frame_id == 'base_link' for sample in samples))
    check(name+'_bearing', abs(samples[-1].bearing_rad-math.atan2(expected[1, 3], expected[0, 3])) < .025)
    return samples[-1]


def drive(v, w=0.):
    message = Twist()
    message.linear.x, message.angular.z = float(v), float(w)
    cmd.publish(message)


try:
    command = (['bash', str(ROOT/'scripts/run_sim.sh')]
               if os.environ.get('LIGHTING_ACCEPTANCE_GUI') == '1'
               else ['ros2', 'launch', 'lighting_tracking_bringup', 'stage3.launch.py', 'gui:=false', 'rviz:=false'])
    sim = launch('simulation', command)
    # Independent native sensor calibration: compare against the Gazebo output.
    launch('native_camera_info', ['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
           '/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
           '--ros-args', '-r', '/camera/camera_info:=/sim/camera_info'])
    check('camera_and_truth_startup', until(lambda: all(data[k] is not None for k in
          ('image', 'info', 'native_info', 'truth', 'debug', 'detections')), 60))
    check('target_initially_visible', until(lambda: data['status'] is not None and data['status'].valid, 15),
          data['status'].reason if data['status'] is not None else None)
    pump(3.)
    check('camera_resolution', (data['image'].width, data['image'].height) == (640, 480))
    check('optical_frame', data['image'].header.frame_id == data['info'].header.frame_id == 'camera_optical_frame')
    native = data['native_info']
    error = float(np.max(np.abs(np.array(native.k)-np.array(data['info'].k))))
    check('intrinsics_match_native_sensor', error < 1e-4,
          {'max_abs_K_error': error, 'K': list(data['info'].k)})
    check('zero_simulated_distortion', np.allclose(native.d, 0.) and np.allclose(data['info'].d, 0.))
    matched = data['image'].header.stamp == data['info'].header.stamp
    check('image_info_timestamp_pair', until(lambda: data['image'].header.stamp == data['info'].header.stamp, 3) or matched)
    baseline = measure('baseline_3m')
    start_reason = len(reason_history)
    pump(2.)
    steady_reasons = reason_history[start_reason:]
    check('steady_tracking_no_false_losses', len(steady_reasons) >= 5 and all(reason == 'tracking' for reason in steady_reasons), dict(Counter(steady_reasons)))
    cv2.imwrite(str(OUT/'apriltag_camera.png'), CvBridge().imgmsg_to_cv2(data['debug'], 'bgr8'))
    # Status and TF use separate DDS topics; delivery order is not guaranteed.
    check('target_transform', until(lambda: buffer.can_transform('base_link', 'target_tag', Time.from_msg(baseline.header.stamp)), 2))

    for name, x, y, yaw in [('near_1_8m', 1.8, 0., 0.), ('far_4m', 4., 0., 0.),
                            ('left_oblique', 3., .5, .25), ('right_oblique', 3., -.5, -.25)]:
        place_target(x, y, yaw=yaw)
        measure(name, .10 if x == 4. else .07)

    place_target(3., 0.)
    joints = launch('joints_move', ['ros2', 'run', 'lighting_control', 'joints',
                    '--lift', '.12', '--pan-deg', '10', '--tilt-deg', '5'])
    check('gimbal_command', until(lambda: joints.poll() is not None, 15) and joints.returncode == 0)
    pump(1.5)
    measure('gimbal_changed')
    joints = launch('joints_home', ['ros2', 'run', 'lighting_control', 'joints',
                    '--lift', '0', '--pan-deg', '0', '--tilt-deg', '0'])
    check('gimbal_home', until(lambda: joints.poll() is not None, 15) and joints.returncode == 0)
    pump(1.)
    old = transform_matrix(data['truth'])[:3, 3].copy()
    pump(1.5, lambda: drive(.12))
    drive(0)
    pump(1.2)
    check('base_actually_moved', np.linalg.norm(transform_matrix(data['truth'])[:3, 3]-old) > .08)
    measure('base_changed')

    place_target(-3., 0.)
    check('out_of_view_invalid', until(lambda: data['status'] is not None and not data['status'].valid and data['status'].reason == 'target_not_found'))
    check('visible_flag_cleared', until(lambda: data['visible'] is False))
    count = pose_count[0]
    pump(1.)
    check('no_stale_pose_publications', pose_count[0] == count)
    check('invalid_pose_cleared', data['status'].range_m == 0. and data['status'].pose.position.x == 0.)

    # A different ID must be detected but must never replace target ID 0.
    model = ROOT/'ros2_ws/src/lighting_tracking_bringup/models/apriltag_1/model.sdf'
    request = f'sdf_filename: "{model}" name: "distractor" pose: {{position: {{x: 3 y: 0 z: 1}} orientation: {{w: 1}}}}'
    service('create', 'EntityFactory', request)
    check('wrong_id_seen', until(lambda: data['detections'] is not None and any(d.id == 1 for d in data['detections'].detections), 10))
    check('wrong_id_not_tracked', data['status'] is not None and not data['status'].valid and data['status'].tag_id == 0)
    service('remove', 'Entity', 'name: "distractor" type: MODEL')
    place_target(3., 0.)
    check('reacquisition', until(lambda: data['status'] is not None and data['status'].valid, 10))

    service('control', 'WorldControl', 'pause: true')
    pump(.2)
    start = time.monotonic()
    check('paused_camera_timeout', until(lambda: not data['status'].valid and data['status'].reason == 'image_timeout', 3))
    check('timeout_bounded_wall_time', time.monotonic()-start < 1.5, time.monotonic()-start)
    count = pose_count[0]
    pump(.5)
    check('paused_no_stale_pose', pose_count[0] == count)
    service('control', 'WorldControl', 'pause: false')
    check('resume_reacquires', until(lambda: data['status'].valid, 8))
    start, count = time.monotonic(), len(history)
    pump(3.)
    rate = (len(history)-count)/(time.monotonic()-start)
    check('tracking_rate', rate >= 5., rate)
    check('launch_still_running', sim.poll() is None)
    result['success'] = True
except Exception as error:
    result['success'] = False
    result['error'] = str(error)
    traceback.print_exc()
finally:
    drive(0)
    for process in reversed(processes):
        stop(process)
    for handle in handles:
        handle.close()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()
    result['passed'] = sum(result['checks'].values())
    result['failed'] = sum(not value for value in result['checks'].values())
    (OUT/'acceptance_results.json').write_text(json.dumps(result, indent=2))
    print(json.dumps({'passed': result['passed'], 'failed': result['failed'], 'success': result['success']}), flush=True)
raise SystemExit(0 if result.get('success') else 1)

