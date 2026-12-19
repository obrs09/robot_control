"""One fresh, headless Gazebo/Nav2 trial. All injections stay in its ROS domain."""
import argparse
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import time
import traceback
import psutil
import rclpy
from lifecycle_msgs.srv import GetState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger, SetBool
from lighting_orbit_interfaces.srv import RunOrbit
from lighting_aim_interfaces.srv import MoveLift
from .config import PROJECT
from .recorder import Recorder
from .metrics import summarize
from .processes import atomic_json, identity, signal_owned, cleanup, tree_refs


class Cancelled(Exception): pass


class Trial:
    def __init__(self, out, case):
        self.out, self.case = out, case
        self.stop_requested = False
        signal.signal(signal.SIGTERM, self.interrupt)
        signal.signal(signal.SIGINT, self.interrupt)
        self.node = Recorder(out)
        self.simulation, self.paused = None, None
        self.result = {'case':case, 'checks':{}, 'success':False, 'outcome':'failed', 'headless':True}
        self.orbit = self.node.create_client(RunOrbit, '/orbit/run')
        self.lift = self.node.create_client(MoveLift, '/mast/move_lift')
        self.reset = self.node.create_client(Trigger, '/navigation/reset_stop')
        self.estop_reset = self.node.create_client(Trigger, '/reset_emergency_stop')
        self.aim = self.node.create_client(SetBool, '/aim/set_enabled')
        self.takeover = self.node.create_publisher(Bool, '/teleop/takeover', 10)
        self.estop = self.node.create_publisher(Bool, '/emergency_stop', 10)

    def interrupt(self, *_): self.stop_requested = True

    def pump(self, duration):
        until = time.monotonic()+duration
        while time.monotonic()<until:
            if self.stop_requested: raise Cancelled('User requested cancellation')
            if self.simulation and self.simulation.poll() is not None:
                raise RuntimeError('Simulation exited unexpectedly')
            rclpy.spin_once(self.node, timeout_sec=.005)
            self.node.tick_recording()

    def wait(self, predicate, timeout):
        end = time.monotonic()+timeout
        while time.monotonic()<end:
            if predicate(): return True
            self.pump(.025)
        return bool(predicate())

    def check(self, name, value, fatal=True):
        self.result['checks'][name] = bool(value)
        print(name+': '+('PASS' if value else 'FAIL'), flush=True)
        if not value and fatal: raise AssertionError(name)

    def call(self, client, request):
        if not self.wait(client.service_is_ready, 10): raise RuntimeError('Missing '+client.srv_name)
        future = client.call_async(request)
        if not self.wait(future.done, 8): raise RuntimeError('Service timeout '+client.srv_name)
        return future.result()

    def ready(self):
        d = self.node.data
        return (all(k in d for k in ('nav','aim','mast','localized','orbit','command')) and self.node.truth
            and d['nav'].motion_permitted and d['aim'].valid and d['aim'].pointing_error_rad<.035
            and d['mast'].state=='auto_tracking' and d['localized'].data)

    def gazebo(self, name, x, y, z, yaw=0.):
        message = f'name: "{name}" position: {{x: {x} y: {y} z: {z}}} orientation: {{z: {math.sin(yaw/2)} w: {math.cos(yaw/2)}}}'
        with (self.out/'scene_operations.log').open('a') as log:
            process = subprocess.Popen(['ign','service','-s','/world/stage5b/set_pose',
                '--reqtype','ignition.msgs.Pose','--reptype','ignition.msgs.Boolean','--timeout','4000',
                '--req',message], stdout=subprocess.PIPE, stderr=log, text=True)
            try:
                if not self.wait(lambda:process.poll() is not None, 7):
                    raise RuntimeError('Scene update timeout')
                output = process.stdout.read()
                log.write(message+'\n'+output+'\n')
                if process.returncode or 'true' not in output: raise RuntimeError('Scene update failed')
            finally:
                if process.poll() is None: process.kill(); process.wait()
                process.stdout.close()

    def obstacle(self, enabled):
        a = math.radians(self.case.get('obstacle_angle', 0.))
        x,y = (3.-2.*math.cos(a),-1.4-2.*math.sin(a)) if enabled else (8.,8.)
        self.gazebo('orbit_obstacle',x,y,.325)
        self.node.obstacles[1].update(x=x,y=y)

    def wall(self, enabled):
        self.gazebo('blocking_wall',1.4 if enabled else 8.,-1.4 if enabled else 8.,.4)
        self.node.obstacles = [o for o in self.node.obstacles if not o.get('blocking')]
        if enabled: self.node.obstacles.append({'x':1.4,'y':-1.4,'sx':5.,'sy':.3,'blocking':True})

    def request(self):
        c = self.case
        return self.call(self.orbit, RunOrbit.Request(start=True,radius_m=c['radius'],speed_mps=c['speed'],
            angle_rad=math.radians(c['angle']), direction=c['direction']))

    def driving(self):
        d = self.node.data
        return d['orbit'].state=='orbiting' and abs(d['command'].linear.x)>.02

    def stopped(self):
        d = self.node.data
        return not d['orbit'].active and abs(d['command'].linear.x)<.001 and abs(d['command'].angular.z)<.001

    def hold(self, name):
        self.pump(.4)
        start = self.node.truth[-1][1][:2,3].copy()
        self.pump(1.2)
        drift = math.dist(start,self.node.truth[-1][1][:2,3])
        self.result[name+'_drift_m'] = drift
        self.check(name, self.stopped() and drift<.01)

    def fault_pid(self, executable):
        matches = re.findall(r'\['+re.escape(executable)+r'-\d+\]: process started with pid \[(\d+)\]', (self.out/'simulation.log').read_text())
        if len(matches)!=1: raise RuntimeError('Ambiguous test process '+executable)
        p = psutil.Process(int(matches[0]))
        if self.simulation.pid not in [a.pid for a in p.parents()] or executable not in ' '.join(p.cmdline()):
            raise RuntimeError('Not an owned test process')
        return identity(p.pid)

    def run(self):
        log = (self.out/'simulation.log').open('w')
        try:
            self.pump(.8)
            self.check('isolated_domain', not any(n in self.node.get_node_names() for n in ('robot_state_publisher','orbit_controller','obstacle_guard')))
            self.simulation = subprocess.Popen(['bash',str(PROJECT/'stage_05b_nav2/scripts/run_sim.sh'),
                'gui:=false','rviz:=false'], stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            self.check('ready', self.wait(self.ready, 90))
            for server in ('planner_server','controller_server','behavior_server'):
                client = self.node.create_client(GetState,'/'+server+'/get_state')
                active = False
                deadline = time.monotonic()+25
                while time.monotonic()<deadline:
                    if self.call(client,GetState.Request()).current_state.id==3: active=True; break
                    self.pump(.2)
                self.check(server+'_active',active)
            self.check('sole_selected_velocity_owner',len(self.node.get_publishers_info_by_topic('/base/selected_cmd_vel'))==1)
            self.check('sole_final_velocity_owner',len(self.node.get_publishers_info_by_topic('/base_controller/cmd_vel_unstamped'))==1)
            kind = self.case['kind']
            self.node.phase = 'setup'
            self.obstacle(kind in ('static','lift'))
            if kind=='blocked': self.wall(True)
            self.pump(1.5)
            self.check('inputs_ready',self.wait(self.ready,15))
            response = self.request()
            self.check('request_accepted',response.accepted)
            self.node.phase = 'navigation'
            self.node.event('request', request_id=response.request_id)
            started = time.monotonic()
            inject_kinds = ('dynamic','lift','tag_loss','scan_loss','takeover','emergency')
            if kind in inject_kinds:
                self.check('driving_before_injection',self.wait(self.driving,90))
                self.pump(.5)
                self.check('still_driving_before_injection',self.driving())
                self.node.phase = 'injected'
                injection = self.node.event('injection',kind=kind)
                if kind=='dynamic': self.obstacle(True)
                elif kind=='lift':
                    answer = self.call(self.lift,MoveLift.Request(lift_m=self.case['lift'],duration_sec=4.))
                    self.check('lift_accepted',answer.accepted)
                elif kind=='tag_loss': self.gazebo('apriltag_target',3.,-1.4,1.25,math.pi)
                elif kind=='scan_loss':
                    self.paused = self.fault_pid('scan_adapter')
                    signal_owned(self.paused,signal.SIGSTOP)
                elif kind=='takeover': self.takeover.publish(Bool(data=True))
                elif kind=='emergency': self.estop.publish(Bool(data=True))
                if kind in ('tag_loss','scan_loss','takeover','emergency'):
                    self.check('fault_stops_motion',self.wait(self.stopped,3.))
                    self.result['stop_response_wall_sec'] = time.monotonic()-injection['wall']
                    self.result['stop_reason'] = self.node.data['orbit'].reason
                    expected = {'scan_loss':{'obstacle_or_navigation_stop','navigation_clearance_unavailable'},
                        'takeover':{'keyboard_takeover'},'emergency':{'emergency_stop','obstacle_or_navigation_stop','navigation_clearance_unavailable'}}
                    if kind in expected:
                        self.check('expected_stop_reason',self.result['stop_reason'] in expected[kind])
                    if kind=='tag_loss': self.check('tag_is_invisible',self.wait(lambda:not self.node.data['target'].valid,2.))
            complete = self.wait(lambda:self.node.data['orbit'].request_id==response.request_id and self.node.data['orbit'].complete,
                max(1.,self.case['timeout']-(time.monotonic()-started)))
            self.check('task_terminated',complete)
            self.result['navigation_success'] = self.node.data['orbit'].success
            self.result['stop_reason'] = self.node.data['orbit'].reason
            expected_stop = kind in ('blocked','tag_loss','scan_loss','takeover','emergency')
            self.check('expected_outcome', not self.node.data['orbit'].success if expected_stop else self.node.data['orbit'].success)
            if kind=='blocked': self.check('blocked_reason',self.node.data['orbit'].reason=='no_safe_front_path')
            self.pump(.2)
            self.node.phase = 'hold'
            self.hold('endpoint_held')
            if kind=='tag_loss': self.gazebo('apriltag_target',3.,-1.4,1.25)
            if self.paused:
                signal_owned(self.paused,signal.SIGCONT); self.paused=None
                self.check('scan_recovers',self.wait(lambda:self.node.data['nav'].scan_valid,10))
                self.check('scan_guard_reset',self.call(self.reset,Trigger.Request()).success)
            if kind=='blocked': self.wall(False)
            if kind=='emergency':
                self.check('emergency_reset',self.call(self.estop_reset,Trigger.Request()).success)
                self.pump(.5)
                self.check('aim_reenabled',self.call(self.aim,SetBool.Request(data=True)).success)
            self.check('tracking_recovers',self.wait(self.ready,15))
            self.hold('no_automatic_restart')
            if kind=='lift':
                self.check('lift_completed',abs(self.node.joints.get('lift_joint',-1)-self.case['lift'])<.01)
                moving = [s for s in self.node.samples if s['phase']=='injected' and abs(s['linear_mps'] or 0)>.02]
                self.check('lift_overlapped_navigation',bool(moving) and max(s['lift_joint'] for s in moving)-min(s['lift_joint'] for s in moving)>.1)
            metrics = summarize(self.node.samples,self.node.resources,self.case,self.node.events)
            self.result['metrics'] = metrics
            self.check('no_viewer_processes',not metrics['viewer_process_seen'],False)
            self.check('measurement_coverage',metrics['beam_coverage']>.95,False)
            self.check('stays_in_front',metrics['max_abs_front_deg'] is not None and metrics['max_abs_front_deg']<self.case['max_front_deg'],False)
            self.check('collision_clearance',metrics['min_clearance_m'] is not None and metrics['min_clearance_m']>self.case['min_clearance'],False)
            if not expected_stop:
                self.check('endpoint_radius',metrics['endpoint_radius_error_m']<.15,False)
                self.check('finite_sweep',abs(metrics['swept_angle_deg']-self.case['direction']*self.case['angle'])<4.,False)
                self.check('continuous_target',metrics['target_visible_ratio']>.97,False)
                self.check('pointing_bound',metrics['beam']['max'] is not None and metrics['beam']['max']<self.case['max_beam_deg'],False)
            self.result['success'] = all(self.result['checks'].values())
            self.result['outcome'] = ('expected_stop' if expected_stop else 'reached_goal') if self.result['success'] else 'failed'
        except Cancelled as error:
            self.result.update(outcome='cancelled',error=str(error))
        except Exception as error:
            self.result.update(outcome='failed',error=str(error))
            traceback.print_exc()
        finally:
            if self.paused: signal_owned(self.paused,signal.SIGCONT)
            self.result.setdefault('metrics',summarize(self.node.samples,self.node.resources,self.case,self.node.events))
            if self.simulation:
                refs = tree_refs(self.simulation.pid)
                # Asynchronous stop request; final command guard is still active
                # while ROS launch and all descendants are shut down.
                if self.orbit.service_is_ready(): self.orbit.call_async(RunOrbit.Request(start=False))
                survivors = cleanup(self.simulation,refs)
                self.result['cleanup_survivors'] = survivors
                if survivors: self.result.update(success=False,outcome='failed',error='Cleanup left owned processes')
            log.close()
            self.node.close()
            self.node.destroy_node()
            atomic_json(self.out/'result.json',self.result)
            print(json.dumps({k:self.result[k] for k in ('success','outcome','checks')}),flush=True)
        return 0 if self.result['success'] else (130 if self.result['outcome']=='cancelled' else 1)


def main():
    parser=argparse.ArgumentParser(); parser.add_argument('--out',required=True)
    args=parser.parse_args(); out=Path(args.out).resolve()
    case=json.loads((out/'case.json').read_text())
    rclpy.init(args=[])
    try: code=Trial(out,case).run()
    finally:
        if rclpy.ok(): rclpy.shutdown()
    raise SystemExit(code)


if __name__=='__main__': main()
