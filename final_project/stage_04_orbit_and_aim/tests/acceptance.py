"""Real Gazebo + camera + keyboard tests; errors use independent world truth."""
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
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.time import Time
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener
from lighting_aim_interfaces.msg import AimStatus, MastStatus
from lighting_aim_interfaces.srv import MoveMast, MoveLift
from lighting_tag_perception.geometry import transform_matrix

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT/'artifacts'
if os.environ.get('LIGHTING_TEST_FOCUS') == 'vision_gap':
    OUT = OUT/'vision_gap'
OUT.mkdir(exist_ok=True, parents=True)
os.environ['ROS_DOMAIN_ID'] = os.environ.get('LIGHTING_TEST_DOMAIN', '84')
os.environ['IGN_PARTITION'] = 'lighting_stage4_acceptance_'+str(os.getpid())
result = {'checks': {}, 'measurements': {}}
processes, handles, samples, events = [], [], [], []
target = np.array([3., .6, 1.25])
master = None


def launch(name, args, **kwargs):
    handle = (OUT/(name+'.log')).open('w')
    handles.append(handle)
    proc = subprocess.Popen(args, stdout=handle, stderr=subprocess.STDOUT,
                            start_new_session=True, **kwargs)
    processes.append(proc)
    return proc


def stop(proc):
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGTERM)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()


rclpy.init(args=[])
node = rclpy.create_node('stage4_acceptance')
node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
buffer = Buffer()
listener = TransformListener(buffer, node)
data = {'joints': {}, 'velocity': {}, 'truth': None, 'aim': None, 'mast': None, 'odom': None, 'keyboard_messages': 0}
retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def joint_state(message):
    data['joints'].update(zip(message.name, message.position))
    data['velocity'].update(zip(message.name, message.velocity))
    if data.get('track_speed'):
        for joint in ('lift_joint', 'pan_joint', 'tilt_joint'):
            data['peak_speed'][joint] = max(data['peak_speed'][joint], abs(data['velocity'].get(joint, 0.)))


def truth(message):
    for transform in message.transforms:
        if transform.child_frame_id == 'lighting_robot':
            data['truth'] = transform.transform


def assign(key):
    return lambda m: data.__setitem__(key, m)


def mast_status(message):
    previous = data['mast']
    data['mast'] = message
    fields = ('mode', 'state', 'lift_busy', 'message', 'request_message', 'request_complete', 'request_success')
    if previous is None or any(getattr(message, field) != getattr(previous, field) for field in fields):
        events.append({'wall': time.monotonic(), 'sim': node.get_clock().now().nanoseconds/1e9,
                       **{field: getattr(message, field) for field in fields}})


node.create_subscription(JointState, '/joint_states', joint_state, 10)
node.create_subscription(TFMessage, '/sim/ground_truth', truth, qos_profile_sensor_data)
node.create_subscription(AimStatus, '/aim/status', assign('aim'), retained)
node.create_subscription(MastStatus, '/mast/status', mast_status, retained)
node.create_subscription(Odometry, '/base_controller/odom', assign('odom'), 10)
node.create_subscription(Twist, '/teleop/cmd_vel',
    lambda msg: data.update(keyboard_messages=data['keyboard_messages']+1), 10)
enable_client = node.create_client(SetBool, '/aim/set_enabled')
manual_client = node.create_client(MoveMast, '/mast/move_manual')
lift_client = node.create_client(MoveLift, '/mast/move_lift')
drive_pub = node.create_publisher(Twist, '/teleop/cmd_vel', 1)


def beam_error():
    # Uses fixture world coordinates and simulator robot truth, never /target/pose.
    base_light = transform_matrix(buffer.lookup_transform('base_link', 'light_frame', Time()).transform)
    world_light = transform_matrix(data['truth']) @ base_light
    vector = target-world_light[:3, 3]
    return float(np.degrees(np.arccos(np.clip(np.dot(world_light[:3, 0], vector)/np.linalg.norm(vector), -1., 1.))))


def snapshot():
    try:
        samples.append({
            'wall': time.monotonic(), 'sim': node.get_clock().now().nanoseconds/1e9,
            'error_deg': beam_error(), 'valid': bool(data['aim'] and data['aim'].valid),
            'state': data['mast'].state if data['mast'] else '',
            'mode': data['mast'].mode if data['mast'] else '',
            'lift_busy': bool(data['mast'] and data['mast'].lift_busy),
            'reason': data['mast'].message if data['mast'] else '',
            'target_age_sec': data['aim'].target_age_sec if data['aim'] else 0.,
            'pan': data['joints'].get('pan_joint', 0.),
            'tilt': data['joints'].get('tilt_joint', 0.),
            'lift': data['joints'].get('lift_joint', 0.),
            'lift_speed': data['velocity'].get('lift_joint', 0.),
            'pan_speed': data['velocity'].get('pan_joint', 0.),
            'tilt_speed': data['velocity'].get('tilt_joint', 0.),
        })
    except Exception:
        pass


def pump(seconds, action=None):
    deadline, next_tick = time.monotonic()+seconds, 0.
    while time.monotonic() < deadline:
        if time.monotonic() >= next_tick:
            if action:
                action()
            snapshot()
            next_tick = time.monotonic()+.05
        rclpy.spin_once(node, timeout_sec=.01)


def until(predicate, seconds=10):
    deadline = time.monotonic()+seconds
    while time.monotonic() < deadline:
        try:
            if predicate():
                return True
        except Exception:
            pass
        rclpy.spin_once(node, timeout_sec=.02)
    try:
        return bool(predicate())
    except Exception:
        return False


def pump_sim(seconds, action=None):
    # GUI rendering may run below real time; motion duration is simulation time.
    end = node.get_clock().now().nanoseconds/1e9+seconds
    deadline = time.monotonic()+seconds*6+5
    while node.get_clock().now().nanoseconds/1e9 < end:
        if time.monotonic() > deadline:
            raise RuntimeError('Simulation clock stalled during motion test')
        pump(.05, action)


def check(name, condition, detail=None):
    result['checks'][name] = bool(condition)
    if detail is not None:
        result['measurements'][name] = detail
    print(name+': '+('PASS' if condition else 'FAIL')+(f' {detail}' if detail is not None else ''), flush=True)
    if not condition:
        raise AssertionError(name)


def enabled(value):
    if not enable_client.wait_for_service(timeout_sec=3):
        raise RuntimeError('Aim mode service unavailable')
    future = enable_client.call_async(SetBool.Request(data=value))
    if not until(future.done, 4):
        raise RuntimeError('Aim mode request timed out')
    return future.result()


def manual(name, args, expected=None, success=True):
    process = launch(name, ['bash', str(ROOT/'scripts/move_joints.sh'), *args])
    check(name+'_exits', until(lambda: process.poll() is not None, 25))
    check(name+'_result', (process.returncode == 0) == success, process.returncode)
    pump(.3)
    if expected:
        errors = {joint: abs(data['joints'][joint]-value) for joint, value in expected.items()}
        check(name+'_feedback', max(errors.values()) < .025, errors)


def gazebo_service(name, kind, request):
    proc = subprocess.run(['ign', 'service', '-s', '/world/stage4/'+name,
                           '--reqtype', 'ignition.msgs.'+kind, '--reptype', 'ignition.msgs.Boolean',
                           '--timeout', '4000', '--req', request], text=True, capture_output=True, timeout=7)
    if proc.returncode or 'true' not in proc.stdout:
        raise RuntimeError(proc.stdout+proc.stderr)


def place(x, y, z):
    global target
    gazebo_service('set_pose', 'Pose', f'name: "apriltag_target" position: {{x: {x} y: {y} z: {z}}} orientation: {{w: 1}}')
    target = np.array([x, y, z])
    pump(.7)


def base_position():
    return transform_matrix(data['truth'])[:3, 3].copy()


def yaw():
    rotation = transform_matrix(data['truth'])[:3, :3]
    return float(math.atan2(rotation[1, 0], rotation[0, 0]))


def settle(name):
    check(name+'_converges', until(lambda: data['aim'] is not None and data['aim'].valid and
          data['mast'].state == 'auto_tracking' and beam_error() < 2., 12))
    start = len(samples)
    pump(1.2)
    errors = [s['error_deg'] for s in samples[start:]]
    check(name+'_error', bool(errors) and max(errors) < 2.,
          {'mean_deg': float(np.mean(errors)), 'max_deg': max(errors)})


def start_lift(height, duration=4.):
    future = lift_client.call_async(MoveLift.Request(lift_m=height, duration_sec=duration))
    if not until(future.done, 4) or not future.result().accepted:
        raise RuntimeError(future.result().message if future.done() else 'Lift service timed out')
    response = future.result()
    if not until(lambda: data['mast'].request_id == response.request_id and data['mast'].lift_busy, 2):
        raise RuntimeError('Lift did not become active')
    return response


def lift_move(name, height, script='move_joints.sh', driving=False):
    before_lift, before_tilt = data['joints']['lift_joint'], data['joints']['tilt_joint']
    before_pan, before_yaw = data['joints']['pan_joint'], yaw()
    process = launch(name, ['bash', str(ROOT/'scripts'/script), '--lift', str(height), '--duration', '4'])
    check(name+'_starts', until(lambda: data['mast'].lift_busy or process.poll() is not None, 15) and
          data['mast'].lift_busy)
    first = len(samples)
    start_time = node.get_clock().now().nanoseconds/1e9
    deadline = time.monotonic()+35
    yaw_changes = []

    def drive_while_lifting():
        elapsed = node.get_clock().now().nanoseconds/1e9-start_time
        key = b'a' if elapsed < 1.25 else b'd' if elapsed < 2.5 else b' '
        os.write(master, key)
        yaw_changes.append(abs(math.atan2(math.sin(yaw()-before_yaw), math.cos(yaw()-before_yaw))))

    while process.poll() is None and time.monotonic() < deadline:
        pump(.05, drive_while_lifting if driving else None)
    if driving:
        os.write(master, b' ')
    check(name+'_completes', process.poll() == 0, process.returncode)
    pump(.5)
    part = samples[first:]
    errors = np.array([s['error_deg'] for s in part])
    metrics = {'rms_deg': float(np.sqrt(np.mean(errors**2))), 'max_deg': float(np.max(errors)),
               'valid_fraction': float(np.mean([s['valid'] for s in part])),
               'lift_start_m': before_lift, 'lift_end_m': data['joints']['lift_joint'],
               'tilt_change_deg': math.degrees(data['joints']['tilt_joint']-before_tilt),
               'lift_peak_speed_m_s': max(abs(s['lift_speed']) for s in part)}
    check(name+'_reaches_height', abs(data['joints']['lift_joint']-height) < .005 and
          abs(data['joints']['lift_joint']-before_lift) > .08, metrics)
    check(name+'_auto_continuous', all(s['mode'] == 'auto' for s in part) and metrics['valid_fraction'] > .95)
    check(name+'_pointing_accuracy', metrics['max_deg'] < (12. if driving else 2.5) and
          metrics['rms_deg'] < (7. if driving else 1.5), metrics)
    check(name+'_tilt_compensates', abs(data['joints']['tilt_joint']-before_tilt) > .03)
    check(name+'_speed_limit', metrics['lift_peak_speed_m_s'] < .17)
    if driving:
        check(name+'_base_turns_during_lift', max(yaw_changes) > .35, max(yaw_changes))
        check(name+'_pan_compensates', max(abs(s['pan']-before_pan) for s in part) > .3)


def check_transient_vision_gap(sim):
    # Suspend only this test's owned detector; physics and joint feedback continue.
    matches = re.findall(r'\[apriltag_detector-\d+\]: process started with pid \[(\d+)\]',
                         (OUT/'simulation.log').read_text())
    if len(matches) != 1:
        raise RuntimeError('Cannot uniquely identify owned detector')
    pid = int(matches[0])
    command_line = Path(f'/proc/{pid}/cmdline').read_bytes()
    if b'/lighting_tag_perception/apriltag_detector' not in command_line:
        raise RuntimeError('Unexpected process; refusing to suspend it')
    ancestor = pid
    while ancestor > 1 and ancestor != sim.pid:
        parent = next(line for line in Path(f'/proc/{ancestor}/status').read_text().splitlines()
                      if line.startswith('PPid:'))
        ancestor = int(parent.split()[1])
    if ancestor != sim.pid:
        raise RuntimeError('Detector does not belong to this test simulation')
    response = start_lift(.25, duration=5.)
    pump(.5)
    os.kill(pid, signal.SIGSTOP)
    try:
        check('short_vision_gap_pauses_lift', until(lambda: data['mast'].state == 'auto_hold' and
              data['mast'].lift_busy, .65))
        # The expired target cannot produce movement while the request waits.
        pump(.10)
        held = data['joints']['lift_joint']
        pump(.04)
        check('short_vision_gap_holds_height', abs(data['joints']['lift_joint']-held) < .005)
    finally:
        os.kill(pid, signal.SIGCONT)
    check('fresh_vision_resumes_lift', until(lambda: data['mast'].state == 'auto_tracking' and
          data['mast'].lift_busy and data['aim'].valid, 3),
          {'state': data['mast'].state, 'request_message': data['mast'].request_message,
           'target_reason': data['aim'].reason})
    check('resumed_lift_completes', until(lambda: data['mast'].request_id == response.request_id and
          data['mast'].request_complete, 20) and data['mast'].request_success)
    check('resumed_lift_reaches_height', abs(data['joints']['lift_joint']-.25) < .005)


try:
    command = (['bash', str(ROOT/'scripts/run_sim.sh')] if os.environ.get('LIGHTING_ACCEPTANCE_GUI') == '1'
               else ['ros2', 'launch', 'lighting_aim_bringup', 'stage4.launch.py', 'gui:=false', 'rviz:=false'])
    sim = launch('simulation', [*command, 'auto_start:=false'])
    check('startup', until(lambda: data['truth'] is not None and data['aim'] is not None and
          data['aim'].valid and data['mast'] is not None and data['mast'].safety_ready and
          'tilt_joint' in data['joints'] and data['odom'] is not None, 65),
          data['aim'].reason if data['aim'] else None)
    pump(2.)
    data['track_speed'] = True
    data['peak_speed'] = dict.fromkeys(('lift_joint', 'pan_joint', 'tilt_joint'), 0.)
    check('only_manager_publishes_mast', [x.node_name for x in node.get_publishers_info_by_topic(
          '/mast_controller/joint_trajectory')] == ['mast_manager'])
    manual('initial_manual', ['--lift', '.1', '--pan-deg', '-10', '--tilt-deg', '-5'],
           {'lift_joint': .1, 'pan_joint': math.radians(-10), 'tilt_joint': math.radians(-5)})
    check('manual_stays_manual', data['mast'].mode == 'manual')
    error_before = beam_error()
    check('initially_misaligned', error_before > 12., error_before)
    stationary = base_position()
    check('enable_stationary_aim', enabled(True).success)
    settle('stationary_aim')
    if os.environ.get('LIGHTING_TEST_FOCUS') == 'vision_gap':
        check_transient_vision_gap(sim)
        result['success'] = True
        raise SystemExit(0)
    check('stationary_base_unchanged', np.linalg.norm(base_position()-stationary) < .02)
    check('lift_held_in_auto', abs(data['joints']['lift_joint']-.1) < .015)
    for name, point in [('higher_left', (3., .9, 1.55)), ('lower_right', (3., -.2, 1.05))]:
        place(*point)
        settle(name)
    place(3., .6, 1.25)
    settle('return_target')

    master, slave = pty.openpty()
    keyboard = launch('keyboard', ['bash', str(ROOT/'scripts/run_keyboard.sh')], stdin=slave)
    os.close(slave)
    check('keyboard_ready', until(lambda: 'Hold/repeat' in (OUT/'keyboard.log').read_text() and
          data['keyboard_messages'] >= 3 and
          any(p.node_name == 'keyboard_teleop' for p in node.get_publishers_info_by_topic('/teleop/cmd_vel')), 12))
    pump(.6)
    moving_samples = []
    for name, key, duration in [('forward', b'w', 2.5), ('left_turn', b'a', 2.),
                                ('right_turn', b'd', 2.), ('reverse', b's', 2.5)]:
        before_position, before_yaw = base_position(), yaw()
        start = len(samples)
        pump_sim(duration, lambda: os.write(master, key))
        os.write(master, b' ')
        pump(.8)
        part = samples[start:]
        moving_samples.extend(part)
        distance = float(np.linalg.norm(base_position()-before_position))
        turn = abs(math.atan2(math.sin(yaw()-before_yaw), math.cos(yaw()-before_yaw)))
        check('keyboard_'+name+'_physical_motion', distance > .15 if key in (b'w', b's') else turn > .45,
              {'distance_m': distance, 'yaw_change_rad': turn})
    errors = np.array([s['error_deg'] for s in moving_samples])
    metric = {'rms_deg': float(np.sqrt(np.mean(errors**2))), 'p95_deg': float(np.percentile(errors, 95)),
              'max_deg': float(np.max(errors)), 'samples': len(errors),
              'valid_fraction': float(np.mean([s['valid'] for s in moving_samples]))}
    check('moving_aim_accuracy', metric['rms_deg'] < 7. and metric['p95_deg'] < 10. and metric['max_deg'] < 15., metric)
    check('moving_target_continuity', metric['valid_fraction'] > .95)
    check('moving_lift_held', max(abs(s['lift']-.1) for s in moving_samples) < .015)
    check('measured_joint_speed_limits', max(abs(s['pan_speed']) for s in moving_samples) < .85 and
          max(abs(s['tilt_speed']) for s in moving_samples) < .65,
          {'pan_rad_s': max(abs(s['pan_speed']) for s in moving_samples),
           'tilt_rad_s': max(abs(s['tilt_speed']) for s in moving_samples)})
    settle('after_driving')

    lift_move('lift_up_while_aiming', .35)
    lift_move('lift_down_while_aiming', 0., script='move_lift.sh')
    lift_move('lift_and_keyboard_turn', .25, driving=True)
    lift_move('lift_return', .1)
    check_transient_vision_gap(sim)
    manual('invalid_auto_lift', ['--lift', '.5'], success=False)
    check('invalid_lift_preserves_auto', data['mast'].mode == 'auto' and not data['mast'].lift_busy)
    settle('after_lifting')

    start_lift(.35)
    pump(.5)
    place(-3., 0., 1.25)
    check('target_loss_holds', until(lambda: data['mast'].state == 'auto_hold' and not data['aim'].valid, 5))
    check('lift_aborted_on_target_loss', not data['mast'].lift_busy and data['mast'].request_complete and
          not data['mast'].request_success)
    pump(.5)
    stopped_lift = data['joints']['lift_joint']
    held = np.array([data['joints'][j] for j in ('pan_joint', 'tilt_joint')])
    pump(1.2)
    drift = float(np.max(np.abs(np.array([data['joints'][j] for j in ('pan_joint', 'tilt_joint')])-held)))
    check('lost_target_no_search_motion', drift < .015, drift)
    check('lost_target_holds_lift', abs(data['joints']['lift_joint']-stopped_lift) < .005)
    place(3., .6, 1.25)
    settle('target_reacquired')
    check('reacquisition_does_not_resume_old_lift', abs(data['joints']['lift_joint']-stopped_lift) < .005)

    manual('manual_override', ['--pan-deg', '0', '--tilt-deg', '0'], {'pan_joint': 0., 'tilt_joint': 0.})
    pump(.8)
    check('auto_does_not_fight_manual', data['mast'].mode == 'manual' and
          abs(data['joints']['pan_joint']) < .025 and abs(data['joints']['tilt_joint']) < .025)
    manual('invalid_joint', ['--lift', '9'], success=False)
    check('reenable_after_manual', enabled(True).success)
    settle('after_manual')

    start_lift(.35)
    pump(.7, lambda: os.write(master, b'a'))
    os.write(master, b'x')
    check('keyboard_emergency_latched', until(lambda: data['mast'].emergency_stopped and data['mast'].mode == 'manual', 3))
    check('emergency_aborts_lift', not data['mast'].lift_busy and data['mast'].request_complete and
          not data['mast'].request_success)
    pump(.6)
    stopped_position, stopped_pan = base_position(), data['joints']['pan_joint']
    stopped_lift = data['joints']['lift_joint']
    pump(.8, lambda: os.write(master, b'w'))
    check('emergency_holds_base', np.linalg.norm(base_position()-stopped_position) < .02)
    check('emergency_holds_mast', abs(data['joints']['pan_joint']-stopped_pan) < .02)
    check('emergency_holds_lift', abs(data['joints']['lift_joint']-stopped_lift) < .005)
    check('auto_rejected_during_stop', not enabled(True).success)
    os.write(master, b' ')
    os.write(master, b'c')
    check('keyboard_reset', until(lambda: not data['mast'].emergency_stopped, 4))
    pump(.5)
    check('reset_does_not_resume_auto', data['mast'].mode == 'manual')
    check('explicit_enable_after_reset', enabled(True).success)
    settle('after_emergency')
    check('emergency_reset_does_not_resume_lift', abs(data['joints']['lift_joint']-stopped_lift) < .005)

    start_lift(.35)
    pump(.5)
    gazebo_service('control', 'WorldControl', 'pause: true')
    check('paused_feedback_watchdog', until(lambda: data['mast'].state in ('feedback_timeout', 'auto_hold'), 2))
    pump(.8)
    check('paused_auto_not_tracking', data['mast'].state == 'feedback_timeout')
    check('paused_lift_aborted', not data['mast'].lift_busy and data['mast'].request_complete and
          not data['mast'].request_success)
    gazebo_service('control', 'WorldControl', 'pause: false')
    settle('after_pause')

    # Long manual moves are streamed as short segments; loss of feedback aborts.
    check('manual_before_pause', enabled(False).success)
    future = manual_client.call_async(MoveMast.Request(set_pan=True,
           pan_rad=data['joints']['pan_joint']+.35, duration_sec=5.))
    check('long_manual_accepted', until(future.done, 4) and future.result().accepted)
    pump(.6)
    gazebo_service('control', 'WorldControl', 'pause: true')
    check('manual_aborted_on_feedback_loss', until(lambda: data['mast'].request_complete and
          not data['mast'].request_success and not data['mast'].manual_busy, 3))
    gazebo_service('control', 'WorldControl', 'pause: false')
    pump(.7)
    held_pan = data['joints']['pan_joint']
    pump(1.)
    check('aborted_manual_does_not_resume', abs(data['joints']['pan_joint']-held_pan) < .02)
    check('final_enable', enabled(True).success)
    settle('final_aim')
    os.write(master, b'\x1b')
    check('keyboard_exits', until(lambda: keyboard.poll() is not None, 5))
    check('simulation_survived', sim.poll() is None)
    check('all_controlled_joint_speeds', all(data['peak_speed'][j] < limit for j, limit in
          [('lift_joint', .17), ('pan_joint', .85), ('tilt_joint', .65)]), data['peak_speed'])
    result['success'] = True
except Exception as error:
    result['success'], result['error'] = False, str(error)
    traceback.print_exc()
finally:
    drive_pub.publish(Twist())
    for proc in reversed(processes):
        stop(proc)
    if master is not None:
        os.close(master)
    for handle in handles:
        handle.close()
    node.destroy_node()
    rclpy.shutdown()
    result['passed'] = sum(result['checks'].values())
    result['failed'] = sum(not value for value in result['checks'].values())
    (OUT/'acceptance_results.json').write_text(json.dumps(result, indent=2))
    (OUT/'motion_samples.json').write_text(json.dumps(samples))
    (OUT/'state_events.json').write_text(json.dumps(events, indent=2))
    print(json.dumps({'passed': result['passed'], 'failed': result['failed'], 'success': result['success']}), flush=True)
raise SystemExit(0 if result.get('success') else 1)

