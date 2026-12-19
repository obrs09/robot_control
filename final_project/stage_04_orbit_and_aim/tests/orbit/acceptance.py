"""Real Gazebo/camera acceptance; all trajectory and beam errors use world truth."""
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
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool, Trigger
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener
from lighting_aim_interfaces.msg import AimStatus, MastStatus
from lighting_aim_interfaces.srv import MoveLift
from lighting_orbit_interfaces.msg import OrbitStatus
from lighting_orbit_interfaces.srv import RunOrbit
from lighting_tag_perception.geometry import transform_matrix
from lighting_orbit_control.polar import wrap

ROOT = Path(__file__).resolve().parents[2]
GUI = os.environ.get('LIGHTING_ACCEPTANCE_GUI') == '1'
OUT = ROOT/'artifacts/orbit'/('gui' if GUI else 'headless')
OUT.mkdir(parents=True, exist_ok=True)
# A fresh DDS domain also isolates repeated launches from old discovery state.
os.environ['ROS_DOMAIN_ID'] = str(20+os.getpid() % 60)
os.environ['IGN_PARTITION'] = 'lighting_orbit_acceptance_'+str(os.getpid())
TARGET = np.array([3., .6, 1.25])
result = {'checks': {}, 'measurements': {}, 'gui': GUI, 'domain': os.environ['ROS_DOMAIN_ID']}
samples, events, processes, handles = [], [], [], []
master, stopped_detector = None, None
rclpy.init(args=[])
node = rclpy.create_node('orbit_acceptance')
node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
buffer = Buffer()
listener = TransformListener(buffer, node)
data = {'orbit': None, 'aim': None, 'mast': None, 'truth': None, 'joints': {}, 'command': None,
        'section': 'startup'}
retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def truth(msg):
    for transform in msg.transforms:
        if transform.child_frame_id == 'lighting_robot':
            data['truth'] = transform_matrix(transform.transform)


def orbit(msg):
    old = data['orbit']
    data['orbit'] = msg
    if old is None or (old.state, old.reason) != (msg.state, msg.reason):
        event = {'wall': time.monotonic(), 'sim': node.get_clock().now().nanoseconds/1e9,
                 'state': msg.state, 'reason': msg.reason, 'request_id': msg.request_id}
        events.append(event)
        print('STATE '+json.dumps(event), flush=True)


node.create_subscription(TFMessage, '/sim/ground_truth', truth, qos_profile_sensor_data)
node.create_subscription(OrbitStatus, '/orbit/status', orbit, retained)
node.create_subscription(AimStatus, '/aim/status', lambda m: data.update(aim=m, aim_at=time.monotonic()), retained)
node.create_subscription(MastStatus, '/mast/status', lambda m: data.update(mast=m), retained)
node.create_subscription(JointState, '/joint_states', lambda m: data['joints'].update(zip(m.name, m.position)), 10)
node.create_subscription(Twist, '/base_controller/cmd_vel_unstamped', lambda m: data.update(command=m), 10)
run_client = node.create_client(RunOrbit, '/orbit/run')
aim_client = node.create_client(SetBool, '/aim/set_enabled')
lift_client = node.create_client(MoveLift, '/mast/move_lift')
reset_client = node.create_client(Trigger, '/reset_emergency_stop')
stop_pub = node.create_publisher(Bool, '/emergency_stop', 1)


def launch(name, args, **kwargs):
    handle = (OUT/(name+'.log')).open('w')
    handles.append(handle)
    process = subprocess.Popen(args, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True, **kwargs)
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


def snapshot():
    if data['truth'] is None or data['orbit'] is None:
        return
    try:
        world_light = data['truth'] @ transform_matrix(buffer.lookup_transform('base_link', 'light_frame', Time()).transform)
        vector = TARGET-world_light[:3, 3]
        error = math.degrees(math.acos(float(np.clip(np.dot(world_light[:3, 0], vector)/np.linalg.norm(vector), -1., 1.))))
        position = data['truth'][:3, 3]
        samples.append({'sim': node.get_clock().now().nanoseconds/1e9, 'wall': time.monotonic(),
            'section': data['section'], 'x': float(position[0]), 'y': float(position[1]),
            'radius': float(np.linalg.norm(position[:2]-TARGET[:2])), 'error_deg': error,
            'state': data['orbit'].state, 'active': data['orbit'].active,
            'request_id': data['orbit'].request_id, 'progress': data['orbit'].progress_rad,
            'estimated_front': data['orbit'].front_angle_rad,
            'estimated_radius': data['orbit'].measured_radius_m,
            'valid': bool(data['aim'] and data['aim'].valid),
            'lift': data['joints'].get('lift_joint', 0.),
            'pan': data['joints'].get('pan_joint', 0.), 'tilt': data['joints'].get('tilt_joint', 0.),
            'v': data['orbit'].linear_mps, 'w': data['orbit'].angular_rps})
    except Exception:
        pass


def pump(seconds, action=None):
    deadline, sample_at = time.monotonic()+seconds, 0.
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.005)
        if time.monotonic() >= sample_at:
            if action:
                action()
            snapshot()
            sample_at = time.monotonic()+.05


def until(predicate, seconds=10):
    deadline = time.monotonic()+seconds
    while time.monotonic() < deadline:
        try:
            if predicate():
                return True
        except (AttributeError, TypeError, KeyError):
            pass
        pump(.05)
    return bool(predicate())


def check(name, condition, details=None):
    result['checks'][name] = bool(condition)
    if details is not None:
        result['measurements'][name] = details
    print(f'{name}: '+('PASS' if condition else 'FAIL')+(f' {details}' if details is not None else ''), flush=True)
    if not condition:
        raise AssertionError(name)


def call(client, request):
    if not client.wait_for_service(timeout_sec=4):
        raise RuntimeError('Service unavailable: '+client.srv_name)
    future = client.call_async(request)
    if not until(future.done, 5):
        raise RuntimeError('Service response timeout: '+client.srv_name)
    return future.result()


def request(direction=1, angle=20., radius=2., speed=.15):
    response = call(run_client, RunOrbit.Request(start=True, radius_m=radius, speed_mps=speed,
                angle_rad=math.radians(angle), direction=direction))
    if not response.accepted:
        print('REQUEST REJECTED: '+response.message, flush=True)
    return response


def ready():
    return (data['mast'] and data['mast'].state == 'auto_tracking' and data['aim'] and
            data['aim'].valid and data['aim'].mode == 'auto' and
            time.monotonic()-data.get('aim_at', 0.) < .15 and data['aim'].target_age_sec < .25 and
            data['aim'].pointing_error_rad < math.radians(2.))


def position():
    return data['truth'][:2, 3].copy()


def held(name):
    pump(.7)
    old = position()
    pump(.8)
    drift = float(np.linalg.norm(position()-old))
    check(name, drift < .01 and abs(data['command'].linear.x) < .001 and abs(data['command'].angular.z) < .001, drift)


def arc(name, direction, angle, lift=False):
    global stopped_detector
    data['section'] = name
    check(name+'_ready', until(ready, 15))
    response = request(direction, angle)
    check(name+'_accepted', response.accepted, response.message)
    check(name+'_duplicate_rejected', not request(direction, angle).accepted)
    check(name+'_entered_circle', until(lambda: data['orbit'].request_id == response.request_id and
          (data['orbit'].state == 'orbiting' or data['orbit'].complete), 90) and data['orbit'].state == 'orbiting',
          data['orbit'].reason)
    initial = position()-TARGET[:2]
    initial_polar = math.atan2(initial[1], initial[0])
    if lift:
        # A brief transport stall must hold the base immediately, and resume
        # only after fresh camera observations and transforms return.
        stopped_detector = owned_process(sim, 'apriltag_detector')
        os.kill(stopped_detector, signal.SIGSTOP)
        check(name+'_short_gap_holds', until(lambda: data['orbit'].state == 'waiting_input', 2))
        pump(.08)
        check(name+'_short_gap_zero_command', abs(data['command'].linear.x) < .001 and abs(data['command'].angular.z) < .001)
        os.kill(stopped_detector, signal.SIGCONT)
        stopped_detector = None
        check(name+'_short_gap_resumes', until(lambda: data['orbit'].state == 'orbiting' or data['orbit'].complete, 3)
              and data['orbit'].state == 'orbiting', data['orbit'].reason)
        response_lift = call(lift_client, MoveLift.Request(lift_m=.25, duration_sec=3.))
        check(name+'_lift_accepted', response_lift.accepted)
    check(name+'_finished', until(lambda: data['orbit'].request_id == response.request_id and data['orbit'].complete, 90))
    check(name+'_success', data['orbit'].success, data['orbit'].reason)
    held(name+'_stays_stopped')
    final = position()-TARGET[:2]
    actual_sweep = direction*wrap(math.atan2(final[1], final[0])-initial_polar)
    check(name+'_actual_angle', abs(math.degrees(actual_sweep)-angle) < 2., math.degrees(actual_sweep))
    rows = [s for s in samples if s['section'] == name and s['state'] == 'orbiting']
    check(name+'_recorded_samples', len(rows) > 30, len(rows))
    radial = np.abs(np.array([s['radius'] for s in rows])-2.)
    errors = np.array([s['error_deg'] for s in rows])
    metrics = {'radius_rms_m': float(np.sqrt(np.mean(radial**2))), 'radius_max_m': float(max(radial)),
               'beam_rms_deg': float(np.sqrt(np.mean(errors**2))), 'beam_max_deg': float(max(errors)),
               'valid_fraction': float(np.mean([s['valid'] for s in rows]))}
    check(name+'_radius', metrics['radius_max_m'] < .10, metrics)
    check(name+'_beam', metrics['beam_max_deg'] < 5.)
    check(name+'_visual_continuity', metrics['valid_fraction'] > .99)
    check(name+'_single_tag_front', all(s['x'] < TARGET[0] and
          abs(math.atan2(s['y']-TARGET[1], TARGET[0]-s['x'])) < math.radians(50.) for s in rows))
    if lift:
        check(name+'_lift_complete', until(lambda: not data['mast'].lift_busy, 10) and data['mast'].request_success)
        check(name+'_lift_feedback', abs(data['joints']['lift_joint']-.25) < .006)


def owned_process(sim, executable):
    matches = re.findall(r'\['+re.escape(executable)+r'-\d+\]: process started with pid \[(\d+)\]',
                         (OUT/'simulation.log').read_text())
    if len(matches) != 1:
        raise RuntimeError('Cannot identify the test-owned '+executable)
    pid = int(matches[0])
    if executable not in Path(f'/proc/{pid}/cmdline').read_text():
        raise RuntimeError('Process PID changed')
    ancestor = pid
    while ancestor not in (0, 1, sim.pid):
        ancestor = int(next(line.split()[1] for line in Path(f'/proc/{ancestor}/status').read_text().splitlines()
                            if line.startswith('PPid:')))
    if ancestor != sim.pid:
        raise RuntimeError('Process is not owned by this test')
    return pid


def gazebo_service(name, kind, message):
    response = subprocess.run(['ign', 'service', '-s', '/world/stage4/'+name,
        '--reqtype', 'ignition.msgs.'+kind, '--reptype', 'ignition.msgs.Boolean',
        '--timeout', '4000', '--req', message], text=True, capture_output=True, timeout=7)
    if response.returncode or 'true' not in response.stdout:
        raise RuntimeError(response.stdout+response.stderr)


try:
    args = ['bash', str(ROOT/'scripts/run_orbit_sim.sh')]
    if not GUI:
        args += ['gui:=false', 'rviz:=false']
    sim = launch('simulation', args)
    check('startup', until(lambda: ready() and data['truth'] is not None and data['orbit'] is not None, 90))
    check('base_idle_on_launch', not data['orbit'].active)
    held('initial_base_stationary')
    check('exclusive_selected_base_publisher', len(node.get_publishers_info_by_topic('/base/selected_cmd_vel')) == 1)
    check('exclusive_mast_publisher', len(node.get_publishers_info_by_topic('/mast_controller/joint_trajectory')) == 1)
    check('invalid_radius_rejected', not request(radius=float('nan')).accepted)
    check('excess_speed_rejected', not request(speed=.5).accepted)
    check('full_circle_rejected', not request(angle=360.).accepted)
    check('front_boundary_rejected', not request(angle=60.).accepted)
    check('invalid_direction_rejected', not request(direction=0).accepted)
    master, slave = pty.openpty()
    keyboard = launch('keyboard', ['bash', str(ROOT/'scripts/run_keyboard.sh')], stdin=slave)
    os.close(slave)
    check('keyboard_ready', until(lambda: 'Hold/repeat' in (OUT/'keyboard.log').read_text(), 15))
    # This continuously publishes idle zero commands throughout both complete arcs.
    arc('ccw_20deg', 1, 20., lift=True)
    arc('cw_40deg', -1, 40.)

    data['section'] = 'keyboard_takeover'
    check('takeover_arc_accepted', request(1, 15.).accepted)
    check('takeover_arc_moving', until(lambda: data['orbit'].active and abs(data['orbit'].angular_rps) > .05, 8))
    os.write(master, b' ')
    check('space_cancels_arc', until(lambda: not data['orbit'].active and data['orbit'].reason == 'keyboard_takeover', 3))
    held('space_holds_base')
    old = position()
    pump(.7, lambda: os.write(master, b'w'))
    check('manual_keyboard_drives_after_takeover', np.linalg.norm(position()-old) > .04,
          float(np.linalg.norm(position()-old)))
    os.write(master, b' ')
    held('manual_key_release_stops')
    check('aim_continues_after_takeover', until(ready, 8))

    data['section'] = 'visual_timeout'
    check('timeout_arc_accepted', request(1, 15.).accepted)
    check('timeout_arc_active', until(lambda: data['orbit'].active, 3))
    stopped_detector = owned_process(sim, 'apriltag_detector')
    os.kill(stopped_detector, signal.SIGSTOP)
    check('visual_timeout_stops', until(lambda: not data['orbit'].active and data['orbit'].complete, 3), data['orbit'].reason)
    held('visual_timeout_holds_base')
    os.kill(stopped_detector, signal.SIGCONT)
    stopped_detector = None
    check('target_reacquired', until(ready, 15))
    pump(1.)
    check('reacquisition_does_not_resume_orbit', not data['orbit'].active)

    data['section'] = 'target_loss'
    check('loss_arc_accepted', request(1, 15.).accepted)
    check('loss_arc_active', until(lambda: data['orbit'].active, 3))
    gazebo_service('set_pose', 'Pose', 'name: "apriltag_target" position: {x: -3 y: 0.6 z: 1.25} orientation: {w: 1}')
    check('target_loss_stops', until(lambda: not data['orbit'].active and not data['aim'].valid, 4))
    held('target_loss_holds_base')
    gazebo_service('set_pose', 'Pose', 'name: "apriltag_target" position: {x: 3 y: 0.6 z: 1.25} orientation: {w: 1}')
    check('visible_target_recovers', until(ready, 15))
    check('visible_target_does_not_restart', not data['orbit'].active)

    data['section'] = 'controller_stall'
    check('stall_arc_accepted', request(1, 15.).accepted)
    check('stall_arc_active', until(lambda: data['orbit'].active and abs(data['orbit'].angular_rps) > .05, 5))
    stopped_detector = owned_process(sim, 'orbit_controller')
    os.kill(stopped_detector, signal.SIGSTOP)
    held('downstream_guard_stops_stalled_controller')
    os.kill(stopped_detector, signal.SIGCONT)
    stopped_detector = None
    check('controller_resume_cancels_old_arc', until(lambda: not data['orbit'].active and
          data['orbit'].reason == 'controller_timer_gap', 3))
    # The lamp node was never paused, so its ready status does not prove that
    # the resumed orbit node has drained stale subscriptions / caught up on TF.
    # Allow fresh input cycles before testing a separate new request.
    pump(.6)
    check('controller_resume_aim_ready', until(ready, 12))

    data['section'] = 'simulation_pause'
    response = request(1, 15.)
    check('pause_arc_accepted', response.accepted, response.message)
    check('pause_arc_active', until(lambda: data['orbit'].active, 3))
    gazebo_service('control', 'WorldControl', 'pause: true')
    check('paused_clock_stops', until(lambda: not data['orbit'].active, 3))
    gazebo_service('control', 'WorldControl', 'pause: false')
    check('unpaused_aim_recovers', until(ready, 15))
    check('unpause_does_not_restart_arc', not data['orbit'].active)

    data['section'] = 'aim_disabled'
    check('aim_disable_arc_accepted', request(1, 15.).accepted)
    check('aim_disable_arc_active', until(lambda: data['orbit'].active, 3))
    check('aim_disabled', call(aim_client, SetBool.Request(data=False)).success)
    check('disabling_aim_stops_orbit', until(lambda: not data['orbit'].active, 3))
    held('aim_disabled_holds_base')
    check('start_rejected_without_aim', not request().accepted)
    check('aim_reenabled', call(aim_client, SetBool.Request(data=True)).success)
    check('aim_recovers', until(ready, 15))

    data['section'] = 'emergency'
    check('emergency_arc_accepted', request(1, 15.).accepted)
    check('emergency_arc_active', until(lambda: data['orbit'].active, 3))
    os.write(master, b'x')
    check('keyboard_emergency', until(lambda: data['mast'].emergency_stopped and not data['orbit'].active, 4))
    held('emergency_holds_base')
    check('start_rejected_during_emergency', not request().accepted)
    check('emergency_reset', call(reset_client, Trigger.Request()).success)
    pump(.7)
    check('reset_does_not_resume', not data['orbit'].active and data['mast'].mode == 'manual')
    check('final_aim_enable', call(aim_client, SetBool.Request(data=True)).success)
    check('final_tracking', until(ready, 15))
    check('stop_service', call(run_client, RunOrbit.Request(start=False)).accepted)
    os.write(master, b'\x1b')
    check('keyboard_exits', until(lambda: keyboard.poll() is not None, 5))
    check('simulation_survived', sim.poll() is None)
    check('automatic_velocity_limits', all(abs(s['v']) <= .201 and abs(s['w']) <= .251 for s in samples if s['active']))
    result['success'] = True
except Exception as error:
    result['success'], result['error'] = False, str(error)
    traceback.print_exc()
finally:
    if stopped_detector is not None:
        os.kill(stopped_detector, signal.SIGCONT)
    for process in reversed(processes):
        stop(process)
    if master is not None:
        os.close(master)
    for handle in handles:
        handle.close()
    node.destroy_node()
    rclpy.shutdown()
    result['passed'] = sum(result['checks'].values())
    result['failed'] = sum(not value for value in result['checks'].values())
    (OUT/'results.json').write_text(json.dumps(result, indent=2))
    (OUT/'samples.json').write_text(json.dumps(samples))
    (OUT/'events.json').write_text(json.dumps(events, indent=2))
    print(json.dumps({k: result[k] for k in ('passed', 'failed', 'success')}), flush=True)
raise SystemExit(0 if result.get('success') else 1)
