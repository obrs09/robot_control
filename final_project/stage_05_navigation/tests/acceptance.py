"""Gazebo scan -> protection -> real base tests, with independent world truth."""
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
OUT = ROOT/'artifacts'/('gui' if GUI else 'headless')
OUT.mkdir(exist_ok=True, parents=True)
os.environ['ROS_DOMAIN_ID'] = str(20+os.getpid() % 60)
os.environ['IGN_PARTITION'] = 'lighting_stage5_test_'+str(os.getpid())
TARGET = np.array([3., .6, 1.25])
obstacle = np.array([1.12, -.72])
result = {'checks': {}, 'measurements': {}, 'gui': GUI}
samples, events, handles, processes = [], [], [], []
master = paused = None
data = {'scan': None, 'scan_count': 0, 'truth': None, 'nav': None, 'orbit': None,
        'aim': None, 'mast': None, 'command': None, 'joints': {}, 'phase': 'startup'}
rclpy.init(args=[])
node = rclpy.create_node('stage5_acceptance')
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


node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
node.create_subscription(TFMessage, '/sim/ground_truth', on_truth, qos_profile_sensor_data)
node.create_subscription(ObstacleStatus, '/navigation/status', on_nav, retained)
node.create_subscription(AimStatus, '/aim/status', assign('aim'), retained)
node.create_subscription(MastStatus, '/mast/status', assign('mast'), retained)
node.create_subscription(OrbitStatus, '/orbit/status', assign('orbit'), retained)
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
        samples.append({'sim': node.get_clock().now().nanoseconds/1e9, 'phase': data['phase'],
            'x': float(data['truth'][0, 3]), 'y': float(data['truth'][1, 3]),
            'gap_m': true_clearance(), 'beam_deg': beam_error(), 'state': n.state, 'reason': n.reason,
            'scale': n.speed_scale, 'input_v': n.requested_linear_mps, 'input_w': n.requested_angular_rps,
            'output_v': n.output_linear_mps, 'output_w': n.output_angular_rps,
            'orbit': data['orbit'].state if data['orbit'] else '', 'aim_valid': bool(data['aim'] and data['aim'].valid),
            'path_clearance': n.clearance_m})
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


def request(direction=1, angle=20.):
    return call(run_client, RunOrbit.Request(start=True, radius_m=2., speed_mps=.15,
                angle_rad=math.radians(angle), direction=direction))


def aimed():
    return data['aim'] and data['aim'].valid and data['aim'].target_age_sec < .25 and data['mast'].state == 'auto_tracking' and data['aim'].pointing_error_rad < .035


def ready():
    return aimed() and data['nav'] and data['nav'].motion_permitted and data['truth'] is not None


def gazebo(name, kind, message):
    r = subprocess.run(['ign', 'service', '-s', '/world/stage5/'+name,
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
    if not GUI:
        command += ['gui:=false', 'rviz:=false']
    simulation = launch('simulation', command)
    check('startup', until(ready, 90), str(data['nav']))
    check('scan_frame', data['scan'].header.frame_id == 'lidar_link')
    check('scan_360_degrees', len(data['scan'].ranges) == 720 and data['scan'].angle_max-data['scan'].angle_min > 6.27)
    old_count, old_time = data['scan_count'], node.get_clock().now().nanoseconds/1e9
    pump(2.)
    frequency = (data['scan_count']-old_count)/(node.get_clock().now().nanoseconds/1e9-old_time)
    check('scan_frequency', 10. < frequency < 18., frequency)
    s = data['scan']
    angles = s.angle_min+np.arange(len(s.ranges))*s.angle_increment
    measured_wall = float(np.median(np.array(s.ranges)[np.abs(angles) < .015]))
    check('known_wall_range', abs(measured_wall-4.95) < .06, measured_wall)
    check('lidar_tf', abs(buffer.lookup_transform('base_link', 'lidar_link', Time()).transform.translation.z-.16) < 1e-5)
    check('exclusive_safe_command', len(node.get_publishers_info_by_topic('/base/safe_cmd_vel')) == 1)
    check('exclusive_final_command', len(node.get_publishers_info_by_topic('/base_controller/cmd_vel_unstamped')) == 1)
    check('base_idle_on_launch', not data['orbit'].active)

    data['phase'] = 'obstructed_arc'
    response = request()
    check('arc_accepted', response.accepted, response.message)
    check('obstacle_latched', until(lambda: data['nav'].stop_latched or data['orbit'].complete, 100) and
          data['nav'].stop_latched and data['nav'].reason == 'obstacle_stop', str(data['nav']))
    check('orbit_cancelled_by_obstacle', until(lambda: not data['orbit'].active and data['orbit'].complete, 4))
    held('obstacle_holds_base')
    rows = [s for s in samples if s['phase'] == 'obstructed_arc']
    slow = [s for s in rows if s['state'] == 'slowing' and s['input_v'] > .02 and .05 < s['scale'] < .90]
    check('progressive_slowdown_observed', len(slow) > 8, len(slow))
    check('curvature_preserved_while_slowing', all(abs(s['output_v']*s['input_w']-s['output_w']*s['input_v']) < 1e-6 for s in slow))
    check('no_contact_independent_truth', min(s['gap_m'] for s in rows) > .10, min(s['gap_m'] for s in rows))
    check('stopped_lamp_tracks', until(aimed, 12) and beam_error() < 2., beam_error())
    check('blocked_restart_rejected', not request(angle=5.).accepted)
    check('reset_rejects_remaining_obstacle', not call(reset_client, Trigger.Request()).success)
    lift = call(lift_client, MoveLift.Request(lift_m=.20, duration_sec=3.))
    check('lift_while_base_stopped', lift.accepted)
    check('lift_reaches_height', until(lambda: abs(data['joints'].get('lift_joint', 0.)-.2) < .006 and not data['mast'].lift_busy, 15))
    check('lift_keeps_aim', until(aimed, 10) and beam_error() < 2.)
    held('lift_does_not_move_base')

    data['phase'] = 'clear_arc'
    place(8., 8.)
    held('removal_does_not_restart')
    check('removal_keeps_latch', data['nav'].stop_latched and not data['orbit'].active)
    check('explicit_reset', call(reset_client, Trigger.Request()).success)
    check('clear_ready', until(ready, 12))
    response = request(angle=10.)
    check('new_arc_after_reset', response.accepted, response.message)
    check('clear_arc_completes', until(lambda: data['orbit'].request_id == response.request_id and data['orbit'].complete, 80) and data['orbit'].success,
          data['orbit'].reason)
    rows = [s for s in samples if s['phase'] == 'clear_arc' and s['orbit'] == 'orbiting']
    check('clear_arc_lamp_accuracy', len(rows) > 10 and max(s['beam_deg'] for s in rows) < 5., max((s['beam_deg'] for s in rows), default=999.))

    master, slave = pty.openpty()
    keyboard = launch('keyboard', ['bash', str(ROOT/'scripts/run_keyboard.sh')], stdin=slave)
    os.close(slave)
    check('keyboard_ready', until(lambda: 'Hold/repeat' in (OUT/'keyboard.log').read_text(), 15))
    pump(1.)
    for phase, key, direction in [('keyboard_forward', b'w', 1.), ('keyboard_reverse', b's', -1.)]:
        data['phase'] = phase
        relative_obstacle(.95*direction, 0.)
        old = data['truth'][:2, 3].copy()
        check(phase+'_stops', until(lambda: data['nav'].stop_latched, 30, lambda: os.write(master, key)))
        os.write(master, b' ')
        check(phase+'_moved_before_stop', np.linalg.norm(data['truth'][:2, 3]-old) > .05)
        held(phase+'_held')
        check(phase+'_clearance', true_clearance() > .10, true_clearance())
        check(phase+'_lamp_tracks', until(aimed, 10))
        clear_reset(phase)

    data['phase'] = 'side_obstacle'
    relative_obstacle(0., .55)
    check('side_proximity_stops_rotation', until(lambda: data['nav'].stop_latched, 4))
    pump(.4, lambda: os.write(master, b'a'))
    os.write(master, b' ')
    held('side_obstacle_holds')
    clear_reset('side')

    for executable, reason in [('scan_adapter', 'scan_timeout'), ('obstacle_guard', 'guard_timer_or_clock_reset')]:
        data['phase'] = executable+'_fault'
        response = request(-1, 5.)
        check(executable+'_arc_accepted', response.accepted, response.message)
        check(executable+'_active', until(lambda: data['orbit'].active and abs(data['command'].angular.z) > .03, 10))
        paused = owned_pid(executable)
        os.kill(paused, signal.SIGSTOP)
        check(executable+'_orbit_stops', until(lambda: not data['orbit'].active, 3))
        held(executable+'_downstream_stops')
        os.kill(paused, signal.SIGCONT)
        paused = None
        check(executable+'_fault_latched', until(lambda: data['nav'].stop_latched and data['nav'].reason == reason, 4), data['nav'].reason)
        check(executable+'_lamp_continues', until(aimed, 10))
        clear_reset(executable)
        check(executable+'_no_auto_resume', not data['orbit'].active)

    data['phase'] = 'emergency'
    check('emergency_arc', request(-1, 5.).accepted)
    check('emergency_active', until(lambda: data['orbit'].active, 4))
    os.write(master, b'x')
    check('emergency_latched', until(lambda: data['mast'].emergency_stopped and not data['orbit'].active, 4))
    held('emergency_base_stopped')
    check('emergency_reset', call(estop_reset, Trigger.Request()).success)
    pump(.5)
    check('emergency_reset_no_motion', not data['orbit'].active and data['mast'].mode == 'manual')
    check('enable_lamp_after_reset', call(aim_client, SetBool.Request(data=True)).success)
    check('final_lamp_tracks', until(aimed, 15))
    os.write(master, b'\x1b')
    check('keyboard_exits', until(lambda: keyboard.poll() is not None, 5))
    check('simulation_survived', simulation.poll() is None)
    result['success'] = True
except Exception as error:
    result['success'], result['error'] = False, str(error)
    traceback.print_exc()
finally:
    if paused is not None:
        os.kill(paused, signal.SIGCONT)
    for p in reversed(processes):
        stop(p)
    if master is not None:
        os.close(master)
    for h in handles:
        h.close()
    node.destroy_node()
    rclpy.shutdown()
    result['passed'] = sum(result['checks'].values())
    result['failed'] = sum(not v for v in result['checks'].values())
    (OUT/'results.json').write_text(json.dumps(result, indent=2))
    (OUT/'samples.json').write_text(json.dumps(samples))
    (OUT/'events.json').write_text(json.dumps(events, indent=2))
    print(json.dumps({k: result[k] for k in ('passed', 'failed', 'success')}), flush=True)
raise SystemExit(0 if result.get('success') else 1)
