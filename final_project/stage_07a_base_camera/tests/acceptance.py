"""Exercise normal service and keyboard entry points and verify the two cameras independently."""
import json
import math
import os
from pathlib import Path
import pty
import signal
import subprocess
import sys
import time
import traceback
import uuid
from xml.etree import ElementTree

import numpy as np
import psutil
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from std_srvs.srv import SetBool
from lighting_aim_interfaces.srv import MoveLift
from lighting_evaluation.processes import atomic_json, cleanup, signal_owned, tree_refs
from lighting_base_camera.recorder import CAMERAS, Recorder, stamp

STAGE=Path(__file__).resolve().parents[1]


def statistics(rows,key,scale=1.):
    values=np.array([r[key]*scale for r in rows if r.get(key) is not None])
    if not len(values): return dict(count=0,rms=None,p95=None,max=None)
    return dict(count=len(values),rms=float(np.sqrt(np.mean(values**2))),
                p95=float(np.percentile(values,95)),max=float(values.max()))


class Trial:
    def __init__(self,out):
        self.out=out
        world=Path(get_package_share_directory('lighting_aim_bringup'))/'worlds/stage4.sdf'
        target=next(x for x in ElementTree.parse(world).findall('.//world/include') if x.findtext('name')=='apriltag_target')
        pose=np.fromstring(target.findtext('pose'),sep=' ')
        if len(pose)!=6 or np.any(pose[3:]!=0): raise ValueError('This trial requires a known world-X tag plane')
        config=Path(get_package_share_directory('lighting_tracking_bringup'))/'config/stage3.yaml'
        self.obs=Recorder(out,pose[:3],yaml.safe_load(config.read_text())['tag']['id'])
        self.lift=self.obs.create_client(MoveLift,'/mast/move_lift')
        self.enable=self.obs.create_client(SetBool,'/aim/set_enabled')
        self.children=[]; self.tty=[]; self.frozen=None
        self.log=(out/'simulation.log').open('w')
        self.result=dict(headless=True,domain=os.environ['ROS_DOMAIN_ID'],partition=os.environ['IGN_PARTITION'],
                         tag_world_m=pose[:3].tolist(),checks={},phases={},success=False)

    def check(self,name,condition,value=None):
        self.result['checks'][name]=dict(passed=bool(condition),value=value)
        if not condition: raise RuntimeError(f'{name} failed: {value}')

    def start(self,args,stdin=subprocess.DEVNULL):
        p=subprocess.Popen(args,stdin=stdin,stdout=self.log,stderr=self.log,start_new_session=True)
        self.children.append(p)
        return p

    def wait(self,condition,seconds,label):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            if condition(): return
            if self.children[0].poll() is not None: raise RuntimeError('ROS launch exited during '+label)
            rclpy.spin_once(self.obs,timeout_sec=.05)
            self.obs.drain()
        raise TimeoutError(label+' (sim '+str(round(self.obs.now,2))+')')

    def hold(self,seconds):
        end=self.obs.now+seconds
        self.wait(lambda:self.obs.now>=end,max(10.,5*seconds),'simulation advance')

    def phase(self,label):
        self.obs.phase=label
        print(label,round(self.obs.now,2),flush=True)

    def call(self,client,request):
        self.wait(client.service_is_ready,20,client.srv_name)
        future=client.call_async(request)
        self.wait(future.done,6,'reply '+client.srv_name)
        return future.result()

    def move_lift(self,label,height):
        self.phase(label)
        reply=self.call(self.lift,MoveLift.Request(lift_m=height,duration_sec=3.5))
        self.check(label+'_accepted',reply.accepted,reply.message)
        self.wait(lambda:self.obs.mast.request_id==reply.request_id and self.obs.mast.request_complete,13,label+' complete')
        self.check(label+'_completed',self.obs.mast.request_success,self.obs.mast.request_message)
        self.hold(.45)

    def keys(self,key,duration):
        self.phase('key_'+key)
        end=self.obs.now+duration
        while self.obs.now<end:
            os.write(self.tty[0],key.encode('ascii')); self.hold(.10)
        os.write(self.tty[0],b' ')
        self.hold(.42)

    def graph(self):
        n=self.obs
        def publishers(topic): return sorted(x.node_name for x in n.get_publishers_info_by_topic(topic))
        def subscribers(topic): return sorted(x.node_name for x in n.get_subscriptions_info_by_topic(topic))
        self.check('sole_target_source',publishers('/target/status')==['base_camera_target_tracker'],publishers('/target/status'))
        self.check('base_detector_feeds_tracker','base_camera_target_tracker' in subscribers('/base_camera/tags/detections'))
        self.check('head_detection_observation_only',subscribers('/head_camera/tags/detections')==[n.get_name()],
                   subscribers('/head_camera/tags/detections'))
        self.check('aim_uses_base_target','aim_controller' in subscribers('/target/status'),subscribers('/target/status'))
        self.check('single_gimbal_writer',publishers('/mast_controller/joint_trajectory')==['mast_manager'])
        self.check('no_viewer',not any(p.name() in ('rviz2','gzclient','Xephyr') or
            ('-g' in p.cmdline() and 'gazebo' in p.cmdline()) for p in psutil.Process(self.children[0].pid).children(recursive=True)))

    def source_loss(self):
        n=self.obs
        matches=[]
        for ref in tree_refs(self.children[0].pid):
            try: args=psutil.Process(ref['pid']).cmdline()
            except psutil.NoSuchProcess: continue
            if '__node:=base_camera_apriltag_detector' in args: matches.append(ref)
        self.check('isolated_base_detector_found',len(matches)==1)
        self.frozen=matches[0]
        signal_owned(self.frozen,signal.SIGSTOP)
        since=n.now
        self.wait(lambda:not n.target.valid and not n.aim.valid and n.mast.state=='auto_hold',4,'base source loss holds gimbal')
        self.hold(.4)
        at,last=next(reversed(n.tags['head'].items()))
        self.check('head_cannot_substitute_lost_base_source',last is not None and at/1e9>since+.15
                   and not n.target.valid and not n.aim.valid and n.mast.state=='auto_hold',
                   dict(head_detected=last is not None,target_valid=n.target.valid,aim_valid=n.aim.valid,mast=n.mast.state))
        signal_owned(self.frozen,signal.SIGCONT); self.frozen=None
        self.wait(lambda:n.target.valid and stamp(n.target)/1e9>since+.3 and n.aim.valid and n.mast.state=='auto_tracking',
                  10,'fresh base image restores tracking')
        self.check('base_source_reacquired',True)

    def assess(self):
        n=self.obs; rows=n.rows
        matched={r['stamp_ns'] for r in rows}
        all_base=set(n.pairs['base'])
        all_head=set(n.pairs['head'])
        self.check('synchronized_video',len(matched)>=140 and len(matched)/max(1,len(all_base|all_head))>.95,
                   dict(pairs=len(matched),base=len(all_base),head=len(all_head)))
        groups={'stationary':['stationary'],'lift':['lift_up','lift_down'],
                'keyboard':['key_w','key_a','key_d','key_s','stop']}
        for phase,labels in groups.items():
            subset=[r for r in rows if r['phase'] in labels]
            count=len(subset)
            entry=dict(frames=count,base_seen=sum(r['base_visible'] for r in subset),
                       head_seen=sum(r['head_visible'] for r in subset),aim_valid=sum(bool(r.get('aim_valid')) for r in subset),
                       spot_cm=statistics(subset,'spot_error_m',100),beam_deg=statistics(subset,'beam_deg'),
                       head_px=statistics(subset,'head_error_px'),base_xyz_cm=statistics(subset,'base_pose_error_m',100))
            self.result['phases'][phase]=entry
            self.check(phase+'_measurement_coverage',count>=15 and min(entry['base_seen'],entry['head_seen'],entry['aim_valid'],
                    entry['spot_cm']['count'],entry['head_px']['count'],entry['base_xyz_cm']['count'])>=.95*count,count)
            self.check(phase+'_base_localization',entry['base_xyz_cm']['p95']<12.,entry['base_xyz_cm']['p95'])
            limits={'stationary':(2.,1.,5.),'lift':(5.,3.,13.),'keyboard':(10.,5.,28.)}[phase]
            self.check(phase+'_pointing',entry['spot_cm']['rms']<limits[0] and entry['beam_deg']['p95']<limits[1] and
                       entry['head_px']['p95']<limits[2],dict(limits_cm_deg_px=limits))
        acquire=[r for r in rows if r['phase']=='acquire' and 'beam_deg' in r]
        self.check('acquired_from_initial_offset',max(r['beam_deg'] for r in acquire)>6. and self.result['phases']['stationary']['beam_deg']['p95']<1.)
        lift_rows=[r for r in rows if r['phase'] in groups['lift']]
        span=lambda subset,k:float(np.ptp([r[k] for r in subset if k in r]))
        self.check('lift_excursion_and_tilt_compensation',span(lift_rows,'lift_joint')>.25 and span(lift_rows,'tilt_joint')>.07,
                   dict(lift_m=span(lift_rows,'lift_joint'),tilt_deg=math.degrees(span(lift_rows,'tilt_joint'))))
        steady=[r for r in rows if r['phase'] in ['stationary',*groups['lift']]]
        self.check('base_stationary_until_teleop',max(span(steady,k) for k in ('x','y','yaw'))<.008)
        driving=[r for r in rows if r['phase'] in groups['keyboard']]
        self.check('keyboard_moves_and_turns_base',span(driving,'x')>.28 and span(driving,'yaw')>.24,
                   dict(x_travel_m=span(driving,'x'),yaw_span_deg=math.degrees(span(driving,'yaw'))))
        self.check('gimbal_compensates_turn',span(driving,'pan_joint')>.18,math.degrees(span(driving,'pan_joint')))
        self.check('predictor_operational',sum(r.get('compensation_mode')=='predictive' for r in driving)>.9*len(driving))
        self.check('keyboard_release_stops',span(driving[-6:],'x')<.005 and span(driving[-6:],'yaw')<.01)

    def run(self):
        n=self.obs
        self.start(['bash',str(STAGE/'scripts/run_sim.sh'),'gui:=false','rviz:=false','auto_start:=false'])
        self.wait(lambda:n.mast and n.mast.safety_ready and n.target and n.target.valid and n.aim and n.aim.valid
                  and n.joints and n.truth and all(n.tags[k] and n.info.get(k) for k in CAMERAS),90,'two cameras and controllers')
        self.graph()
        master,slave=pty.openpty(); self.tty=[master,slave]
        self.start(['ros2','run','lighting_control','keyboard'],stdin=slave)
        self.wait(lambda:any(x.node_name=='keyboard_teleop' for x in n.get_publishers_info_by_topic('/teleop/cmd_vel')),20,'keyboard ready')
        self.phase('acquire'); self.hold(.7)
        retro=self.call(self.enable,SetBool.Request(data=True))
        self.check('automatic_aim_enabled',retro.success,retro.message)
        self.wait(lambda:n.mast.state=='auto_tracking' and n.aim.valid and n.aim.pointing_error_rad<math.radians(.7),12,'lamp acquires tag')
        self.hold(.4)
        self.phase('stationary'); self.hold(2.6)
        self.move_lift('lift_up',.30); self.move_lift('lift_down',.05)
        for key,seconds in [('w',2.8),('a',.95),('d',1.28),('s',1.20)]: self.keys(key,seconds)
        self.phase('stop'); self.hold(1.3)
        n.phase=None
        self.hold(.65)
        self.assess()
        self.source_loss()

    def close(self):
        if self.frozen: signal_owned(self.frozen,signal.SIGCONT)
        if self.tty:
            os.write(self.tty[0],b' \x1b')
        survivors=[]
        for process in reversed(self.children):
            if process.poll() is None: survivors.extend(cleanup(process,tree_refs(process.pid)))
        for fd in self.tty: os.close(fd)
        self.log.close()
        self.obs.close(); self.obs.destroy_node()
        self.check('owned_processes_cleaned',not survivors,survivors)


def main():
    root=STAGE/'artifacts'/'runs'
    run=time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6]
    out=root/run; out.mkdir(parents=True)
    print('Run',out,flush=True)
    rclpy.init(args=[])
    trial=Trial(out)
    def stop(*_): raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM,stop)
    try:
        try:
            trial.run()
        finally:
            trial.close()
        trial.result['success']=True
    except BaseException as exc:
        trial.result['error']=str(exc) or type(exc).__name__
        traceback.print_exc()
    finally:
        atomic_json(out/'result.json',trial.result)
        if rclpy.ok(): rclpy.shutdown()
    print('Passed',sum(c['passed'] for c in trial.result['checks'].values()),'checks;',trial.result['success'],flush=True)
    if not trial.result['success']: return 1
    from lighting_base_camera.render import render
    media=render(out)
    print('GIF verified',media,flush=True)
    return 0


if __name__=='__main__': sys.exit(main())
