"""Real Nav2 + Gazebo acceptance, checked against independent world truth."""
import json
import math
import os
from pathlib import Path
import pty
import re
import signal
import subprocess
import time
import traceback
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from nav_msgs.msg import Path as NavPath
from lifecycle_msgs.srv import GetState
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger, SetBool
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener
from lighting_aim_interfaces.msg import AimStatus, MastStatus
from lighting_aim_interfaces.srv import MoveLift
from lighting_orbit_interfaces.msg import OrbitStatus
from lighting_orbit_interfaces.srv import RunOrbit
from lighting_navigation_interfaces.msg import ObstacleStatus
from lighting_tag_perception.geometry import transform_matrix

ROOT = Path(__file__).resolve().parents[1]
GUI = os.environ.get('LIGHTING_ACCEPTANCE_GUI') == '1'
OUT = ROOT/'artifacts'/os.environ.get('LIGHTING_TEST_VARIANT', 'gui' if GUI else 'headless')
OUT.mkdir(exist_ok=True, parents=True)
os.environ['ROS_DOMAIN_ID'] = str(20+os.getpid() % 60)
os.environ['IGN_PARTITION'] = 'lighting_stage5b_test_'+str(os.getpid())
TARGET = np.array([3., -1.4, 1.25])
obstacle = np.array([1., -1.4])
result = {'checks': {}, 'measurements': {}, 'gui': GUI, 'success': False}
samples, events, handles, processes = [], [], [], []
master = paused = None
plans = []
data_localized = [False]
data = {'scan': None, 'scan_count': 0, 'truth': None, 'nav': None, 'orbit': None,
        'aim': None, 'mast': None, 'command': None, 'joints': {}, 'phase': 'startup'}
rclpy.init(args=[])
node = rclpy.create_node('stage5b_acceptance')
node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
buffer = Buffer()
listener = TransformListener(buffer, node)
retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def assign(name):
    return lambda m: data.update({name: m})


def on_scan(msg):
    data['scan'], data['scan_count'] = msg, data['scan_count']+1
    if data['scan_count'] == 20:
        print('SCAN CHECK '+str([(i, round(msg.ranges[i], 3)) for i in range(0, len(msg.ranges), 60)]), flush=True)


def on_truth(msg):
    for tf in msg.transforms:
        if tf.child_frame_id == 'lighting_robot':
            data['truth'] = transform_matrix(tf.transform)


def on_nav(msg):
    old = data['nav']
    if old is None or (old.state, old.reason) != (msg.state, msg.reason):
        event = {'sim': node.get_clock().now().nanoseconds/1e9, 'state': msg.state, 'reason': msg.reason}
        events.append(event)
        print('NAV '+json.dumps(event), flush=True)
    data['nav'] = msg


node.create_subscription(NavPath, '/nav2_orbit/path', lambda msg: plans.append(msg), retained)
node.create_subscription(Bool, '/tag_localization/ready', lambda msg: data_localized.__setitem__(0, msg.data), retained)
node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
node.create_subscription(TFMessage, '/sim/ground_truth', on_truth, qos_profile_sensor_data)
node.create_subscription(ObstacleStatus, '/navigation/status', on_nav, retained)
node.create_subscription(AimStatus, '/aim/status', assign('aim'), retained)
node.create_subscription(MastStatus, '/mast/status', assign('mast'), retained)
def on_orbit(msg):
    if data['orbit'] is None or data['orbit'].state != msg.state:
        print('ORBIT '+msg.state+': '+msg.reason, flush=True)
    data['orbit'] = msg
node.create_subscription(OrbitStatus, '/orbit/status', on_orbit, retained)
node.create_subscription(Twist, '/base_controller/cmd_vel_unstamped', assign('command'), 10)
node.create_subscription(JointState, '/joint_states', lambda m: data['joints'].update(zip(m.name, m.position)), 10)
run_client = node.create_client(RunOrbit, '/orbit/run')
reset_client = node.create_client(Trigger, '/navigation/reset_stop')
estop_reset = node.create_client(Trigger, '/reset_emergency_stop')
aim_client = node.create_client(SetBool, '/aim/set_enabled')
lift_client = node.create_client(MoveLift, '/mast/move_lift')


def launch(name, command, **kwargs):
    handle = (OUT/(name+'.log')).open('w')
    handles.append(handle)
    process = subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True, **kwargs)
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
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()


def beam_error():
    light = data['truth'] @ transform_matrix(buffer.lookup_transform('base_link', 'light_frame', Time()).transform)
    vector = TARGET-light[:3, 3]
    return math.degrees(math.acos(float(np.clip(np.dot(vector, light[:3, 0])/np.linalg.norm(vector), -1., 1.))))


def true_clearance():
    # Distance from independent simulator base centre to the box's closest
    # surface, minus a conservative 0.34 m robot bounding disc.
    delta = np.maximum(np.abs(data['truth'][:2, 3]-obstacle)-.15, 0.)
    return float(np.linalg.norm(delta)-.34)


def snapshot():
    if data['nav'] is None or data['truth'] is None:
        return
    try:
        n = data['nav']
        samples.append({'wall': time.monotonic(), 'scan_count': data['scan_count'], 'sim': node.get_clock().now().nanoseconds/1e9, 'phase': data['phase'],
            'x': float(data['truth'][0, 3]), 'y': float(data['truth'][1, 3]),
            'gap_m': true_clearance(), 'beam_deg': beam_error(), 'state': n.state, 'reason': n.reason,
            'scale': n.speed_scale, 'input_v': n.requested_linear_mps, 'input_w': n.requested_angular_rps,
            'output_v': n.output_linear_mps, 'output_w': n.output_angular_rps,
            'orbit': data['orbit'].state if data['orbit'] else '', 'aim_valid': bool(data['aim'] and data['aim'].valid),
            'path_clearance': n.clearance_m, 'front_deg': math.degrees(math.atan2(TARGET[1]-data['truth'][1, 3], TARGET[0]-data['truth'][0, 3])), 'radius_m': float(np.linalg.norm(data['truth'][:2, 3]-TARGET[:2])),
            'pan_rad': data['joints'].get('pan_joint', 0.), 'lamp_limited': bool(data['aim'] and data['aim'].limited),
            'yaw_rad': math.atan2(data['truth'][1, 0], data['truth'][0, 0])})
    except Exception:
        pass


def pump(seconds, action=None):
    end, next_sample = time.monotonic()+seconds, 0.
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.005)
        if time.monotonic() >= next_sample:
            if action:
                action()
            snapshot()
            next_sample = time.monotonic()+.05


def until(predicate, seconds=10, action=None):
    end = time.monotonic()+seconds
    while time.monotonic() < end:
        try:
            if predicate():
                return True
        except (TypeError, KeyError, AttributeError):
            pass
        pump(.05, action)
    return bool(predicate())


def check(name, condition, detail=None):
    result['checks'][name] = bool(condition)
    if detail is not None:
        result['measurements'][name] = detail
    print(name+': '+('PASS' if condition else 'FAIL')+(f' {detail}' if detail is not None else ''), flush=True)
    if not condition:
        raise AssertionError(name)


def call(client, request):
    if not client.wait_for_service(timeout_sec=4):
        raise RuntimeError('Missing '+client.srv_name)
    future = client.call_async(request)
    if not until(future.done, 5):
        raise RuntimeError('Service timeout '+client.srv_name)
    return future.result()


def request(direction=1, angle=60.):
    return call(run_client, RunOrbit.Request(start=True, radius_m=2., speed_mps=.15,
                angle_rad=math.radians(angle), direction=direction))


def aimed():
    return data['aim'] and data['aim'].valid and data['aim'].target_age_sec < .25 and data['mast'].state == 'auto_tracking' and data['aim'].pointing_error_rad < .035


def ready():
    return aimed() and data['nav'] and data['nav'].motion_permitted and data_localized[0] and data['truth'] is not None


def gazebo(name, kind, message):
    r = subprocess.run(['ign', 'service', '-s', '/world/stage5b/'+name,
        '--reqtype', 'ignition.msgs.'+kind, '--reptype', 'ignition.msgs.Boolean',
        '--timeout', '4000', '--req', message], capture_output=True, text=True, timeout=7)
    if r.returncode or 'true' not in r.stdout:
        raise RuntimeError(r.stdout+r.stderr)


def place(x, y):
    global obstacle
    gazebo('set_pose', 'Pose', f'name: "orbit_obstacle" position: {{x: {x} y: {y} z: 0.325}} orientation: {{w: 1}}')
    obstacle = np.array([x, y])
    pump(.5)


def relative_obstacle(x, y):
    xy = data['truth'][:2, :2] @ np.array([x, y]) + data['truth'][:2, 3]
    place(*xy)


def held(name):
    pump(.6)
    old = data['truth'][:2, 3].copy()
    pump(.8)
    drift = float(np.linalg.norm(data['truth'][:2, 3]-old))
    check(name, drift < .01 and abs(data['command'].linear.x) < .001 and abs(data['command'].angular.z) < .001, drift)


def clear_reset(name):
    place(8., 8.)
    check(name+'_fresh_lidar', until(lambda: data['nav'].scan_valid, 8))
    response = call(reset_client, Trigger.Request())
    check(name+'_reset', response.success, response.message)
    check(name+'_ready', until(ready, 12))


def owned_pid(executable):
    matches = re.findall(r'\['+re.escape(executable)+r'-\d+\]: process started with pid \[(\d+)\]', (OUT/'simulation.log').read_text())
    if len(matches) != 1:
        raise RuntimeError('Cannot identify owned '+executable)
    pid = int(matches[0])
    if executable not in Path(f'/proc/{pid}/cmdline').read_text():
        raise RuntimeError('PID identity changed')
    ancestor = pid
    while ancestor not in (0, 1, simulation.pid):
        ancestor = int(next(line.split()[1] for line in Path(f'/proc/{ancestor}/status').read_text().splitlines() if line.startswith('PPid:')))
    if ancestor != simulation.pid:
        raise RuntimeError('Not a test-owned process')
    return pid


try:
    command = ['bash', str(ROOT/'scripts/run_sim.sh')]
    if not GUI: command += ['gui:=false', 'rviz:=false']
    simulation = launch('simulation', command)
    check('startup', until(ready, 90), str(data['nav']))
    for name in ('planner_server', 'controller_server', 'behavior_server'):
        client = node.create_client(GetState, '/'+name+'/get_state')
        deadline = time.monotonic()+20
        while time.monotonic() < deadline:
            if client.wait_for_service(timeout_sec=.1) and call(client, GetState.Request()).current_state.id == 3:
                break
            pump(.1)
        check(name+'_active', call(client, GetState.Request()).current_state.id == 3)
    check('single_selected_command_owner', len(node.get_publishers_info_by_topic('/base/selected_cmd_vel')) == 1)
    check('single_final_command_owner', len(node.get_publishers_info_by_topic('/base_controller/cmd_vel_unstamped')) == 1)
    check('nav2_command_publisher', len(node.get_publishers_info_by_topic('/nav2/cmd_vel')) == 1)
    check('base_idle', not data['orbit'].active)
    check('full_circle_rejected', not request(angle=360.).accepted)
    check('back_sector_request_rejected', not request(-1, 60.).accepted)
    check('tag_map_tf', buffer.can_transform('tag_map', 'base_link', Time()))

    data['phase'] = 'obstructed_arc'
    response = request()
    check('detour_accepted', response.accepted, response.message)
    check('detour_completed', until(lambda: data['orbit'].request_id == response.request_id and data['orbit'].complete, 240) and data['orbit'].success, data['orbit'].reason)
    held('endpoint_held')
    rows = [s for s in samples if s['phase'] == 'obstructed_arc']
    orbit_rows = [s for s in rows if s['orbit'] == 'orbiting']
    check('actual_nav2_paths', len(plans) > 5, len(plans))
    check('detour_moves_outside_circle', len(orbit_rows) > 20 and max(s['radius_m'] for s in orbit_rows) > 2.65, max((s['radius_m'] for s in orbit_rows), default=0))
    check('returns_to_requested_radius', abs(rows[-1]['radius_m']-2.) < .15, rows[-1]['radius_m'])
    sweep = rows[-1]['front_deg']-rows[0]['front_deg']
    check('actual_finite_angle', abs(sweep-60.) < 4., sweep)
    check('entire_route_stays_front', max(abs(s['front_deg']) for s in rows) < 44., max(abs(s['front_deg']) for s in rows))
    check('obstacle_avoided_independent_truth', min(s['gap_m'] for s in rows) > .15, min(s['gap_m'] for s in rows))
    check('lamp_tracks_during_detour', max(s['beam_deg'] for s in rows) < 8., max(s['beam_deg'] for s in rows))
    check('visual_continuity', sum(s['aim_valid'] for s in rows)/len(rows) > .97)
    check('guard_never_bypassed', not data['nav'].stop_latched)
    check('endpoint_lamp_tracks', until(aimed, 10) and beam_error() < 2., beam_error())

    data['phase'] = 'clear_return'
    place(8., 8.)
    pump(2.)  # Allow lidar rays to clear the old obstacle cells.
    response = request(-1)
    check('clear_return_accepted', response.accepted, response.message)
    check('clear_return_completed', until(lambda: data['orbit'].request_id == response.request_id and data['orbit'].complete, 180) and data['orbit'].success, data['orbit'].reason)
    held('clear_return_held')
    rows = [s for s in samples if s['phase'] == 'clear_return']
    check('clear_path_near_circle', max(s['radius_m'] for s in rows) < 2.4)
    check('clear_return_front_sector', max(abs(s['front_deg']) for s in rows) < 44.)
    check('clear_return_lamp_tracks', max(s['beam_deg'] for s in rows) < 8., max(s['beam_deg'] for s in rows))

    data['phase'] = 'dynamic_obstacle'
    response = request()
    check('dynamic_accepted', response.accepted, response.message)
    check('dynamic_already_driving', until(lambda: data['orbit'].state == 'orbiting' and abs(data['command'].linear.x) > .03, 25))
    old_plans = len(plans)
    place(3.-2.*math.cos(math.radians(5)), -1.4-2.*math.sin(math.radians(5)))
    check('dynamic_completed', until(lambda: data['orbit'].request_id == response.request_id and data['orbit'].complete, 240) and data['orbit'].success, data['orbit'].reason)
    held('dynamic_endpoint_held')
    rows = [s for s in samples if s['phase'] == 'dynamic_obstacle']
    check('dynamic_new_paths', len(plans)-old_plans > 5, len(plans)-old_plans)
    check('dynamic_detour', max(s['radius_m'] for s in rows) > 2.65, max(s['radius_m'] for s in rows))
    check('dynamic_clearance', min(s['gap_m'] for s in rows) > .15, min(s['gap_m'] for s in rows))
    check('dynamic_front_sector', max(abs(s['front_deg']) for s in rows) < 44.)
    check('dynamic_lamp_tracks', max(s['beam_deg'] for s in rows) < 8., max(s['beam_deg'] for s in rows))

    data['phase'] = 'blocked_sector'
    place(8., 8.)
    gazebo('set_pose', 'Pose', 'name: "blocking_wall" position: {x: 1.4 y: -1.4 z: 0.4} orientation: {w: 1}')
    pump(2.)
    response = request(-1)
    check('blocked_request_accepted', response.accepted, response.message)
    check('blocked_path_stops', until(lambda: data['orbit'].request_id == response.request_id and data['orbit'].complete, 20) and not data['orbit'].success, data['orbit'].reason)
    check('blocked_path_reason', data['orbit'].reason == 'no_safe_front_path', data['orbit'].reason)
    held('blocked_path_held')
    check('blocked_lamp_tracks', aimed() and beam_error() < 2., beam_error())
    gazebo('set_pose', 'Pose', 'name: "blocking_wall" position: {x: 8 y: 8 z: 0.4} orientation: {w: 1}')
    pump(2.)
    held('obstacle_removal_does_not_restart')

    data['phase'] = 'keyboard_takeover'
    master, slave = pty.openpty()
    keyboard = launch('keyboard', ['bash', str(ROOT/'scripts/run_keyboard.sh')], stdin=slave)
    os.close(slave)
    check('keyboard_ready', until(lambda: 'Hold/repeat' in (OUT/'keyboard.log').read_text(), 15))
    response = request(-1, 10.)
    check('takeover_request_accepted', response.accepted, response.message)
    check('takeover_driving', until(lambda: data['orbit'].active and abs(data['command'].linear.x) > .03, 25))
    os.write(master, b' ')
    check('keyboard_cancels_nav2', until(lambda: not data['orbit'].active and data['orbit'].reason == 'keyboard_takeover', 3))
    held('late_nav2_result_cannot_restart')
    old = data['truth'][:2, 3].copy()
    pump(.6, lambda: os.write(master, b'w'))
    os.write(master, b' ')
    check('manual_driving_after_cancel', np.linalg.norm(data['truth'][:2, 3]-old) > .02)
    held('manual_stop')
    check('manual_lamp_tracks', until(aimed, 10) and beam_error() < 2., beam_error())

    # Stall only processes owned by this test. Sensor/localization and Nav2
    # failures must all close the existing command gate, with no auto-resume.
    for executable, reason, limit in (
            ('controller_server', 'nav2_command_timeout', 3.),
            ('planner_server', 'nav2_planner_timeout', 5.),
            ('tag_localizer', None, 3.),
            ('scan_adapter', 'obstacle_or_navigation_stop', 3.)):
        data['phase'] = 'fault_'+executable
        check(executable+'_ready', until(ready, 15))
        response = request(-1, 10.)
        check(executable+'_request', response.accepted, response.message)
        check(executable+'_driving', until(lambda: data['orbit'].active and abs(data['command'].linear.x) > .03, 25))
        paused = owned_pid(executable)
        os.kill(paused, signal.SIGSTOP)
        stopped = until(lambda: not data['orbit'].active, limit)
        os.kill(paused, signal.SIGCONT)
        paused = None
        check(executable+'_failure_stops', stopped, data['orbit'].reason)
        if reason:
            check(executable+'_stop_reason', data['orbit'].reason == reason, data['orbit'].reason)
        held(executable+'_no_auto_restart')
        if executable == 'scan_adapter':
            clear_reset('laser_restored')
        else:
            check(executable+'_recovers', until(ready, 15))
        check(executable+'_lamp_independent', aimed() and beam_error() < 2., beam_error())

    data['phase'] = 'lift_and_stop'
    lift_response = call(lift_client, MoveLift.Request(lift_m=.20, duration_sec=3.))
    check('lift_request', lift_response.accepted)
    check('lift_tracks', until(lambda: abs(data['joints'].get('lift_joint', -1)-.20) < .01 and aimed(), 15) and beam_error() < 2., beam_error())
    response = request(-1, 10.)
    check('estop_request', response.accepted, response.message)
    check('estop_driving', until(lambda: data['orbit'].active and abs(data['command'].linear.x) > .03, 25))
    os.write(master, b'x')
    check('estop_cancels_nav2', until(lambda: not data['orbit'].active, 3))
    held('estop_held')
    check('estop_reset', call(estop_reset, Trigger.Request()).success)
    pump(.5)  # Propagate the safety reset to the independent mast node.
    check('aim_reenabled', call(aim_client, SetBool.Request(data=True)).success)
    held('reset_does_not_restart_nav2')
    check('lamp_recovers_after_reset', until(aimed, 15) and beam_error() < 2., beam_error())
    os.write(master, b'\x1b')
    check('keyboard_exits', until(lambda: keyboard.poll() is not None, 5))
    result['success'] = True
except Exception as error:
    result['success'], result['error'] = False, str(error)
    (OUT/'failure_processes.log').write_text(subprocess.run(['ps', '-eo', 'pid,ppid,stat,pcpu,wchan:25,args'], capture_output=True, text=True).stdout)
    traceback.print_exc()
    if os.environ.get('LIGHTING_DEBUG_FAILURE') == '1':
        print('Keeping failed test live for 45 seconds for stack inspection', flush=True)
        pump(45.)
finally:
    if paused is not None: os.kill(paused, signal.SIGCONT)
    for p in reversed(processes): stop(p)
    if master is not None: os.close(master)
    for h in handles: h.close()
    node.destroy_node()
    if rclpy.ok(): rclpy.shutdown()
    result['passed'] = sum(result['checks'].values())
    result['failed'] = sum(not v for v in result['checks'].values())
    (OUT/'results.json').write_text(json.dumps(result, indent=2))
    (OUT/'samples.json').write_text(json.dumps(samples))
    (OUT/'events.json').write_text(json.dumps(events, indent=2))
    (OUT/'plans.json').write_text(json.dumps([[(p.pose.position.x, p.pose.position.y) for p in path.poses] for path in plans]))
    print(json.dumps({k: result[k] for k in ('passed', 'failed', 'success')}), flush=True)
raise SystemExit(0 if result.get('success') else 1)
