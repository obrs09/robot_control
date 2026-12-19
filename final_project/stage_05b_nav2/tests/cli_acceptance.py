"""Check user-facing scripts; optionally leave a fresh idle GUI demo open."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from types import SimpleNamespace
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from lighting_navigation_interfaces.msg import ObstacleStatus
from lighting_aim_interfaces.msg import AimStatus, MastStatus
from lighting_orbit_interfaces.msg import OrbitStatus
from geometry_msgs.msg import Twist
from lifecycle_msgs.srv import GetState

parser = argparse.ArgumentParser()
parser.add_argument('--keep-demo', action='store_true')
args = parser.parse_args()
root = Path(__file__).resolve().parents[1]
out = root/'artifacts/cli'
out.mkdir(parents=True, exist_ok=True)
os.environ['ROS_DOMAIN_ID'] = '0' if args.keep_demo else str(20+os.getpid() % 60)
os.environ['IGN_PARTITION'] = 'lighting_stage5b' if args.keep_demo else 'stage5b_cli_'+str(os.getpid())
rclpy.init(args=[])
node = rclpy.create_node('stage5b_cli_acceptance')
data, checks = {}, {}
retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
for key, message, topic in [('nav', ObstacleStatus, '/navigation/status'),
        ('aim', AimStatus, '/aim/status'), ('mast', MastStatus, '/mast/status'),
        ('orbit', OrbitStatus, '/orbit/status'), ('command', Twist, '/base_controller/cmd_vel_unstamped')]:
    node.create_subscription(message, topic, lambda m, key=key: data.update({key:m}), retained if key != 'command' else 10)


def until(predicate, seconds=10):
    end = time.monotonic()+seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.01)
        if predicate():
            return True
    return False


def check(name, value):
    checks[name] = bool(value)
    print(name+': '+('PASS' if value else 'FAIL'), flush=True)
    if not value:
        for key in ('nav', 'orbit', 'command'):
            print(key+': '+str(data.get(key)), flush=True)
        raise AssertionError(name)


def cli(name, script, *arguments):
    # Keep consuming reliable telemetry while a CLI is running. Blocking this
    # subscriber can otherwise exert DDS back-pressure on the robot publishers.
    path = out/(name+'.log')
    with path.open('w') as output:
        process = subprocess.Popen(['bash', str(root/'scripts'/script), *arguments], stdout=output, stderr=subprocess.STDOUT)
        if not until(lambda: process.poll() is not None, 20):
            process.terminate()
            process.wait(timeout=5)
            raise RuntimeError('CLI timeout: '+name)
    return SimpleNamespace(returncode=process.returncode, stdout=path.read_text())


simulation = log = None
success = False
try:
    until(lambda: False, 1.5)
    check('no_conflicting_simulation', not any(n in ('robot_state_publisher', 'orbit_controller', 'obstacle_guard') for n in node.get_node_names()))
    log = (out/'simulation.log').open('w')
    command = ['bash', str(root/'scripts/run_sim.sh')]
    if not args.keep_demo:
        command += ['gui:=false', 'rviz:=false']
    simulation = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    check('demo_ready', until(lambda: all(k in data for k in ('nav', 'aim', 'mast', 'orbit', 'command')) and data['nav'].motion_permitted and data['aim'].valid and data['mast'].state == 'auto_tracking', 90))
    for name in ('planner_server', 'controller_server', 'behavior_server'):
        client = node.create_client(GetState, '/'+name+'/get_state')
        check(name+'_available', client.wait_for_service(timeout_sec=20))
        deadline, active = time.monotonic()+20, False
        while time.monotonic() < deadline:
            future = client.call_async(GetState.Request())
            if until(future.done, 5) and future.result().current_state.id == 3:
                active = True
                break
            until(lambda: False, .2)
        check(name+'_active', active)
    response = cli('status', 'navigation.sh', 'status')
    check('navigation_status', response.returncode == 0 and 'clear:' in response.stdout and 'latched=False' in response.stdout)
    check('obstacle_clear', cli('clear', 'obstacle.sh', 'clear').returncode == 0)
    until(lambda: False, .5)
    response = cli('reset', 'navigation.sh', 'reset')
    check('navigation_reset', response.returncode == 0 and 'Protection reset' in response.stdout)
    check('obstacle_place', cli('place', 'obstacle.sh', 'place').returncode == 0)
    check('blocking_wall_place', cli('block', 'obstacle.sh', 'block').returncode == 0)
    check('blocking_wall_clear', cli('unblock', 'obstacle.sh', 'unblock').returncode == 0)
    check('orbit_status_cli', cli('orbit_status', 'orbit.sh', 'status').returncode == 0)
    response = cli('invalid_arc', 'orbit.sh', 'start', '--angle', '360')
    check('invalid_arc_rejected', response.returncode != 0)
    check('stop_cli', cli('stop', 'orbit.sh', 'stop').returncode == 0)
    check('lamp_off_cli', cli('aim_off', 'set_aim.sh', 'off').returncode == 0 and until(lambda: data['mast'].mode == 'manual'))
    check('lamp_on_cli', cli('aim_on', 'set_aim.sh', 'on').returncode == 0 and until(lambda: data['mast'].state == 'auto_tracking' and data['aim'].valid))
    response = cli('final_status', 'navigation.sh', 'status')
    print(response.stdout, flush=True)
    check('final_base_idle', until(lambda: not data['orbit'].active and abs(data['command'].linear.x) < .001 and abs(data['command'].angular.z) < .001 and data['nav'].motion_permitted))
    check('demo_survived', simulation.poll() is None)
    success = True
finally:
    if simulation and not (success and args.keep_demo) and simulation.poll() is None:
        simulation.send_signal(signal.SIGINT)
        try:
            simulation.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(simulation.pid, signal.SIGTERM)
            simulation.wait(timeout=10)
    if success and args.keep_demo:
        (out/'demo.json').write_text(json.dumps({'pid': simulation.pid, 'ros_domain': 0, 'ign_partition': 'lighting_stage5b', 'base': 'idle', 'world': 'default obstacle restored'}, indent=2))
    if log:
        log.close()
    node.destroy_node()
    rclpy.shutdown()
    result = {'success': success, 'checks': checks, 'passed': sum(checks.values()), 'failed': sum(not x for x in checks.values())}
    (out/'results.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result), flush=True)
raise SystemExit(0 if success else 1)
