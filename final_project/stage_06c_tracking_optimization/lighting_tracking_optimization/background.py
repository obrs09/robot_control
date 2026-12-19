"""Detached headless session with identity-checked, session-scoped cleanup."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid
from lighting_evaluation.processes import alive, atomic_json, cleanup, identity, signal_owned, tree_refs

ROOT = Path(__file__).resolve().parents[1]
ARTIFACTS = ROOT/'artifacts'
STATE = ARTIFACTS/'background.json'


def read_state():
    return json.loads(STATE.read_text()) if STATE.exists() else {'state':'not_started'}


def worker(run):
    stop = False
    def request_stop(*_):
        nonlocal stop
        stop = True
    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)
    state = {'state':'starting', 'owner':identity(os.getpid()), 'run':str(run),
             'ros_domain_id':os.environ['ROS_DOMAIN_ID'], 'ign_partition':os.environ['IGN_PARTITION'],
             'headless':True, 'started':time.strftime('%Y-%m-%d %H:%M:%S')}
    atomic_json(STATE, state)
    process = None
    owned = {}
    try:
        with (run/'simulation.log').open('w') as log:
            process = subprocess.Popen(['bash', str(ROOT/'scripts/run_sim.sh'), 'gui:=false', 'rviz:=false'],
                stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            state.update(state='process_running', simulation=identity(process.pid))
            atomic_json(STATE, state)
            while not stop and process.poll() is None:
                for ref in tree_refs(process.pid):
                    owned[(ref['pid'], ref['start_ticks'])] = ref
                time.sleep(.2)
            if not stop:
                state.update(error='Simulation launcher exited', returncode=process.returncode)
    except Exception as error:
        state['error'] = str(error)
    finally:
        state['state'] = 'stopping'
        atomic_json(STATE, state)
        if process:
            for ref in tree_refs(process.pid):
                owned[(ref['pid'], ref['start_ticks'])] = ref
        survivors = cleanup(process, list(owned.values())) if process else []
        state.update(state='failed' if survivors or state.get('error') else 'stopped', cleanup_survivors=survivors)
        atomic_json(STATE, state)
        atomic_json(run/'session.json', state)


def main():
    parser = argparse.ArgumentParser(description='Stage 6C headless session')
    parser.add_argument('command', choices=['start', 'status', 'stop', '_worker'])
    parser.add_argument('--run')
    args = parser.parse_args()
    ARTIFACTS.mkdir(exist_ok=True)
    if args.command == '_worker':
        worker(Path(args.run))
        return
    # Concurrent start requests cannot both create sessions.
    with (ARTIFACTS/'background.lock').open('w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        state = read_state()
        live = alive(state.get('owner', {}))
        if args.command == 'start':
            if live: raise RuntimeError('6C already has a background session; use status.sh or stop.sh')
            run = ARTIFACTS/'sessions'/(time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6])
            run.mkdir(parents=True)
            with (run/'worker.log').open('w') as log:
                process = subprocess.Popen([sys.executable, '-s', '-m', 'lighting_tracking_optimization.background',
                    '_worker', '--run', str(run)], stdin=subprocess.DEVNULL, stdout=log,
                    stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic()+8.
            while time.monotonic()<deadline and process.poll() is None:
                state = read_state()
                if state.get('run') == str(run) and state['state'] == 'process_running': break
                time.sleep(.1)
            else:
                raise RuntimeError('Session failed to start; inspect '+str(run/'worker.log'))
            print('6C 已在后台启动，不打开窗口；模型和传感器仍需约 20–60 秒准备。')
            print('ROS 域：'+state['ros_domain_id']+'；日志：'+str(run/'simulation.log'))
        elif args.command == 'status':
            if state.get('owner') and not live and state['state'] in ('starting', 'process_running', 'stopping'):
                state['state'] = 'interrupted_owner_missing'
            print(json.dumps(state, ensure_ascii=False, indent=2))
        elif args.command == 'stop':
            if not live:
                print('没有正在运行的 6C 后台会话。')
                return
            import psutil
            command = psutil.Process(state['owner']['pid']).cmdline()
            if 'lighting_tracking_optimization.background' not in command or state['run'] not in command:
                raise RuntimeError('Session identity does not match; no process was stopped')
            signal_owned(state['owner'], signal.SIGTERM)
            print('已请求停止；本次仿真将在后台清理，日志保留。')


if __name__ == '__main__':
    try: main()
    except RuntimeError as error:
        print(str(error), file=sys.stderr)
        raise SystemExit(2)
