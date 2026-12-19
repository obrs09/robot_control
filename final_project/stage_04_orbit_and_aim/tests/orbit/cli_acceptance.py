"""Exercise actual CLI completion, rejection, Ctrl+C cancellation and stop.

Use --keep-demo to leave a successful GUI session open in ROS domain 0.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist
from lighting_aim_interfaces.msg import AimStatus, MastStatus
from lighting_orbit_interfaces.msg import OrbitStatus

parser = argparse.ArgumentParser()
parser.add_argument('--keep-demo', action='store_true')
args = parser.parse_args()
ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/'artifacts/orbit'
OUT.mkdir(parents=True, exist_ok=True)
os.environ['ROS_DOMAIN_ID'] = '0' if args.keep_demo else str(20+os.getpid() % 60)
os.environ['IGN_PARTITION'] = 'lighting_orbit_cli_'+str(os.getpid())
processes, handles, result = [], [], {'checks': {}}


def launch(name, command):
    file = (OUT/(name+'.log')).open('w')
    handles.append(file)
    process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=file,
                               stderr=subprocess.STDOUT, start_new_session=True)
    processes.append(process)
    return process


def cli(name, *arguments):
    return launch('cli_'+name, ['bash', str(ROOT/'scripts/orbit.sh'), *arguments])


rclpy.init(args=[])
node = rclpy.create_node('orbit_cli_acceptance')
data = {}
retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(AimStatus, '/aim/status', lambda m: data.update(aim=m), retained)
node.create_subscription(MastStatus, '/mast/status', lambda m: data.update(mast=m), retained)
node.create_subscription(OrbitStatus, '/orbit/status', lambda m: data.update(orbit=m), retained)
node.create_subscription(Twist, '/base_controller/cmd_vel_unstamped', lambda m: data.update(command=m), 10)


def until(predicate, seconds=10):
    deadline = time.monotonic()+seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.02)
        if predicate():
            return True
    return bool(predicate())


def check(name, valid):
    result['checks'][name] = bool(valid)
    print(name+': '+('PASS' if valid else 'FAIL'), flush=True)
    if not valid:
        raise AssertionError(name)


def ready():
    return (all(k in data for k in ('aim', 'mast', 'orbit', 'command')) and
            data['mast'].state == 'auto_tracking' and data['aim'].valid and
            data['aim'].target_age_sec < .25 and data['aim'].pointing_error_rad < .035)


def base_stopped():
    return not data['orbit'].active and abs(data['command'].linear.x) < .001 and abs(data['command'].angular.z) < .001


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


try:
    command = ['bash', str(ROOT/'scripts/run_orbit_sim.sh')]
    if not args.keep_demo:
        command += ['gui:=false', 'rviz:=false']
    simulation = launch('demo', command)
    check('demo_ready', until(ready, 90))
    process = cli('complete', 'start', '--radius', '2.2', '--speed', '.12', '--angle', '5', '--direction', 'ccw')
    check('waiting_cli_completes', until(lambda: process.poll() is not None, 90) and process.returncode == 0)
    check('completed_with_lamp_tracking', until(lambda: base_stopped() and ready() and data['orbit'].success, 8))
    check('configured_radius_used', abs(data['orbit'].measured_radius_m-2.2) < .08)
    process = cli('status', 'status')
    check('status_command', until(lambda: process.poll() is not None) and process.returncode == 0 and
          'completed' in (OUT/'cli_status.log').read_text())
    process = cli('invalid', 'start', '--angle', '360')
    check('invalid_cli_rejected', until(lambda: process.poll() is not None) and process.returncode != 0 and base_stopped())
    process = cli('interrupt', 'start', '--radius', '2.2', '--angle', '5', '--direction', 'cw')
    check('interrupt_request_started', until(lambda: data['orbit'].active and
          'Arc accepted' in (OUT/'cli_interrupt.log').read_text(), 15))
    os.killpg(process.pid, signal.SIGINT)
    check('ctrl_c_stops_base', until(base_stopped, 5))
    check('ctrl_c_reports_cancellation', until(lambda: process.poll() is not None, 8) and
          'Arc cancelled; base stopped.' in (OUT/'cli_interrupt.log').read_text())
    check('ctrl_c_keeps_lamp_auto', until(ready, 8))
    process = cli('no_wait', 'start', '--radius', '2.2', '--angle', '5', '--direction', 'cw', '--no-wait')
    check('no_wait_returns_while_active', until(lambda: process.poll() is not None, 15) and
          process.returncode == 0 and data['orbit'].active)
    process = cli('stop', 'stop')
    check('explicit_stop_command', until(lambda: process.poll() is not None, 15) and process.returncode == 0)
    check('explicit_stop_holds_base', until(base_stopped, 5))
    check('final_demo_tracking', until(ready, 10))
    result['success'] = True
    if args.keep_demo:
        (OUT/'demo.json').write_text(json.dumps({'pid': simulation.pid, 'ros_domain_id': 0,
            'ign_partition': os.environ['IGN_PARTITION'], 'base_stopped': True}, indent=2))
except Exception as error:
    result['success'], result['error'] = False, str(error)
    raise
finally:
    for process in reversed(processes):
        if args.keep_demo and result.get('success') and process is simulation:
            continue
        stop(process)
    for handle in handles:
        handle.close()
    node.destroy_node()
    rclpy.shutdown()
    result['passed'] = sum(result['checks'].values())
    (OUT/'cli_results.json').write_text(json.dumps(result, indent=2))
