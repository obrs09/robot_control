"""Headless lap test. Only this observer reads Gazebo truth and the scene camera."""
import argparse
from collections import OrderedDict
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import traceback
import uuid
from xml.etree import ElementTree

import cv2
import numpy as np
import psutil
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import TransformException
from lighting_tag_perception.geometry import transform_matrix
from lighting_evaluation.processes import atomic_json,cleanup,tree_refs,signal_owned
from lighting_base_camera.recorder import Recorder,put,stamp

STAGE=Path(__file__).resolve().parents[1]


class LapRecorder(Recorder):
    def __init__(self,out):
        world=ElementTree.parse(STAGE/'worlds/room.sdf')
        tags=world.findall(".//include[name='apriltag_target']")
        if len(tags)!=1: raise ValueError('World must contain exactly one tag')
        xyz=np.fromstring(tags[0].findtext('pose'),sep=' ')[:3]
        super().__init__(out,xyz,0)
        self.status={}; self.timeline=OrderedDict(); self.scene=OrderedDict()
        self.events=[]; self.previous_event=None; self.scene_writer=None
        self.create_subscription(String,'/orbit360/status',self.on_status,10)
        self.create_subscription(Image,'/orbit360/scene',self.on_scene,qos_profile_sensor_data)

    def on_status(self,msg):
        self.status=json.loads(msg.data); at=self.status['stamp_ns']
        put(self.timeline,at,self.status,100)
        event=(self.status['request_id'],self.status['phase'])
        if event!=self.previous_event:
            self.events.append(self.status.copy()); self.previous_event=event
            print('State',event,'sim',round(at/1e9,2),self.status['reason'],flush=True)

    def on_scene(self,m):
        put(self.scene,stamp(m),m,12)

    def sample(self,at):
        row=super().sample(at)
        state=next((s for t,s in reversed(self.timeline.items()) if t<=at and at-t<350_000_000),{})
        row.update(phase=state.get('phase','unknown'),request_id=state.get('request_id',0),
                   progress_rad=state.get('progress_rad',0.),pose_map=state.get('pose_map'),
                   map_target=state.get('target_map'),last_visual_stamp_ns=state.get('last_visual_stamp_ns'),
                   correction_m=state.get('correction_m'))
        if 'beam_deg' in row:
            # Avoid the singular frontal-plane intersection when the lamp is edge-on to the board.
            if 'x' in row:
                try:
                    tf=self.tf.lookup_transform('base_link','light_frame',Time(nanoseconds=at))
                    local_light=transform_matrix(tf.transform)
                    t=min(self.truth,key=lambda k:abs(k-at))
                    if abs(t-at) < 45_000_000:
                        matrix=self.truth[t]
                        origin=matrix[:3,:3]@local_light[:3,3]+matrix[:3,3]
                        axis=matrix[:3,:3]@local_light[:3,0]
                        offset=self.world_target-origin
                        row['light_origin_world']=origin.tolist()
                        row['light_axis_world']=axis.tolist()
                        row['axis_miss_m']=float(np.linalg.norm(np.cross(offset,axis)))
                except TransformException: pass
        scene_stamp=min(self.scene,key=lambda t:abs(t-at)) if self.scene else None
        valid=scene_stamp is not None and abs(scene_stamp-at)<=125_000_000
        if valid:
            m=self.scene[scene_stamp]
            frame=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3)
            if m.encoding=='rgb8': frame=cv2.cvtColor(frame,cv2.COLOR_RGB2BGR)
            elif m.encoding!='bgr8': raise ValueError('Unexpected scene frame')
        else: frame=np.zeros((480,720,3),np.uint8)
        if self.scene_writer is None:
            self.scene_writer=cv2.VideoWriter(str(self.out/'scene.avi'),cv2.VideoWriter_fourcc(*'MJPG'),10.,(720,480))
            if not self.scene_writer.isOpened(): raise RuntimeError('Cannot record scene')
        self.scene_writer.write(frame)
        row['scene_stamp_ns']=scene_stamp if valid else None
        return row

    def close(self):
        if self.scene_writer is not None: self.scene_writer.release()
        super().close()


class Trial:
    def __init__(self,out,mode,recorder_class=LapRecorder):
        self.out=out; self.mode=mode; self.n=recorder_class(out)
        self.launch=None; self.frozen=None
        self.log=(out/'simulation.log').open('w')
        self.start_service=self.n.create_client(Trigger,'/orbit360/start')
        self.stop_service=self.n.create_client(Trigger,'/orbit360/stop')
        self.result=dict(success=False,checks={},case=mode,headless=True,world_tag=self.n.world_target.tolist(),
                         domain=os.environ['ROS_DOMAIN_ID'],partition=os.environ['IGN_PARTITION'])

    def check(self,name,condition,details=None):
        self.result['checks'][name]={'passed':bool(condition),'detail':details}
        if not condition: raise RuntimeError(f'{name}: {details}')

    def wait(self,condition,timeout,label):
        start=time.monotonic()
        while time.monotonic()-start<timeout:
            if condition(): return
            if self.launch.poll() is not None: raise RuntimeError('Simulator exited during '+label)
            rclpy.spin_once(self.n,timeout_sec=.025); self.n.drain()
        raise TimeoutError(label+'; status '+str(self.n.status)+'; mast '+str(self.n.mast.state if self.n.mast else None))

    def hold(self,sec):
        until=self.n.now+sec
        self.wait(lambda:self.n.now>=until,max(8.,sec*4),'simulation clock')

    def call(self,service):
        self.wait(service.service_is_ready,25,service.srv_name)
        f=service.call_async(Trigger.Request()); self.wait(f.done,6,'service reply')
        return f.result()

    def graph(self):
        n=self.n
        subs=lambda t:sorted(x.node_name for x in n.get_subscriptions_info_by_topic(t))
        pubs=lambda t:sorted(x.node_name for x in n.get_publishers_info_by_topic(t))
        self.check('real_vision_from_base_only',pubs('/target/status')==['base_camera_target_tracker'] and
                   'base_camera_target_tracker' in subs('/base_camera/tags/detections') and
                   subs('/head_camera/tags/detections')==[n.get_name()])
        self.check('memory_and_vision_separate',pubs('/orbit360/reference')==['memory_orbit'] and
                   'aim_controller' in subs('/orbit360/reference') and 'aim_controller' not in subs('/target/status'))
        self.check('independent_room_localization',pubs('/orbit360/map_pose')==['room_localizer'] and
                   'room_localizer' in subs('/scan') and 'room_localizer' in subs('/base_controller/odom') and
                   'room_localizer' not in subs('/target/status'))
        self.check('truth_only_used_for_validation',subs('/sim/ground_truth')==[n.get_name()] and subs('/orbit360/scene')==[n.get_name()])
        self.check('guarded_base_output',pubs('/base/selected_cmd_vel')==['memory_orbit'] and
                   pubs('/base_controller/cmd_vel_unstamped')==['command_guard'] and 'obstacle_guard' in subs('/base/selected_cmd_vel'))
        self.check('viewer_free',not any(p.name() in ('rviz2','gzclient','Xephyr') for p in psutil.Process(self.launch.pid).children(recursive=True)))

    def run(self):
        n=self.n
        self.launch=subprocess.Popen(['bash',str(STAGE/'scripts/run_sim.sh'),'camera_mode:=base_memory','gui:=false','rviz:=false'],
                        stdin=subprocess.DEVNULL,stdout=self.log,stderr=self.log,start_new_session=True)
        self.wait(lambda:n.status.get('pose_map') is not None and n.target and n.target.valid and n.aim and n.aim.valid
                  and n.aim.pointing_error_rad<.025 and n.mast and n.mast.state=='auto_tracking' and n.scene,100,'lock and settle')
        self.graph()
        n.phase='record'; self.hold(1.1)
        reply=self.call(self.start_service); self.check('normal_start',reply.success,reply.message)
        self.wait(lambda:n.status.get('active'),3,'started status')
        self.check('duplicate_request_rejected',not self.call(self.start_service).success)
        if self.mode=='fault':
            self.wait(lambda:n.status['phase']=='orbit' and n.status['progress_rad']>.12,50,'blind cruise')
            refs=tree_refs(self.launch.pid)
            for ref in refs:
                try: args=psutil.Process(ref['pid']).cmdline()
                except psutil.NoSuchProcess: continue
                if 'lighting_memory_orbit.localizer' in args:
                    self.frozen=ref; break
            self.check('test_owns_localizer',self.frozen is not None)
            signal_owned(self.frozen,signal.SIGSTOP); before=time.monotonic()
            self.wait(lambda:n.status['phase']=='stopped',3,'localization fault stops lap')
            self.check('localization_loss_stops',n.status['reason']=='independent_map_localization_stale',time.monotonic()-before)
            signal_owned(self.frozen,signal.SIGCONT); self.frozen=None; self.hold(2.)
            self.check('no_auto_restart',not n.status['active'] and n.status['phase']=='stopped')
            poses=[(r['x'],r['y']) for r in n.rows[-6:] if 'x' in r]
            self.check('stopped_after_recovery',len(poses)>=5 and np.ptp(poses,axis=0).max()<.005)
        else:
            self.wait(lambda:n.status['phase'] in ('complete','stopped'),195,'full lap')
            self.check('returned_successfully',n.status['phase']=='complete',n.status['reason'])
            self.hold(1.4); n.phase=None; self.hold(.5)
            self.analyze()

    def analyze(self):
        n=self.n; rows=n.rows; tag=n.world_target
        active=[r for r in rows if r['request_id']==1 and r['phase'] not in ('complete','idle','unknown')]
        orbit=[r for r in rows if r['phase']=='orbit' and 'x' in r]
        angle=np.unwrap([math.atan2(r['y']-tag[1],r['x']-tag[0]) for r in orbit])
        # Include the first post-orbit pose to capture the end of the last sample interval.
        end=next(r for r in rows if r['phase']=='face' and 'x' in r)
        signed_sweep=np.degrees(np.unwrap(np.r_[angle,math.atan2(end['y']-tag[1],end['x']-tag[0])])[-1]-angle[0])
        close=float(np.hypot(end['x']-orbit[0]['x'],end['y']-orbit[0]['y']))
        radius=np.array([math.hypot(r['x']-tag[0],r['y']-tag[1]) for r in orbit])
        beam=np.array([r['beam_deg'] for r in active if 'beam_deg' in r])
        axis=np.array([r['axis_miss_m'] for r in active if 'axis_miss_m' in r])
        blind=[r for r in orbit if not r['base_visible']]
        rear=[r for r in orbit if r['x']>tag[0]+.7]
        status=n.status; correction=status['correction_m']; seen=status['correction_stamps_ns']
        after=[r for r in rows if r['phase']=='complete' and r['base_visible']]
        errors=[np.linalg.norm(np.array(r['pose_map'][:2])-[r['x'],r['y']]) for r in orbit if r['pose_map']]
        self.result['metrics']=dict(truth_sweep_deg=float(signed_sweep),closure_m=close,
             radius_min_m=float(radius.min()),radius_max_m=float(radius.max()),map_base_p95_m=float(np.percentile(errors,95)),
             active_samples=len(active),beam_measurements=len(beam),beam_rms_deg=float(np.sqrt(np.mean(beam**2))),
             beam_peak_deg=float(max(beam)),beam_p95_deg=float(np.percentile(beam,95)),axis_rms_cm=float(100*np.sqrt(np.mean(axis**2))),
             axis_peak_cm=float(100*max(axis)),blind_orbit_samples=len(blind),orbit_samples=len(orbit),backside_samples=len(rear),
             return_correction_cm=100*correction,return_frames=len(seen),first_visual_stamp_ns=status['initial_visual_stamp_ns'],
             return_visual_stamps_ns=seen,initial_map=status['initial_map'],corrected_map=status['target_map'],
             paired_frames=len(rows),sim_elapsed_s=rows[-1]['sim_s']-rows[0]['sim_s'])
        for name,passed in {
            'all_lap_states':all(any(r['phase']==p for r in rows) for p in ('entry','align','orbit','face','reacquire','settle','complete')),
            'one_physical_revolution':358.<abs(signed_sweep)<362. and close<.12 and np.max(abs(radius-2.))<.15,
            'localization_matches_truth':np.percentile(errors,95)<.07,
            'backside_without_decoding':len(rear)>60 and all(not r['base_visible'] and not r['head_visible'] for r in rear),
            'blind_cruise':len(blind)>.85*len(orbit) and (blind[-1]['sim_s']-blind[0]['sim_s']>35),
            'lamp_continuous':len(beam)>=.98*len(active) and max(beam)<5. and np.percentile(beam,95)<2.
                and sum(bool(r.get('aim_valid')) for r in active)>=.98*len(active),
            'blind_lamp_verified':sum(r.get('beam_deg',99.)<5. for r in blind)>=.98*len(blind),
            'memory_frozen_entire_lap':all(np.allclose(r['map_target'],status['initial_map']) for r in orbit),
            'independent_fresh_return_images':len(set(seen))>=5 and min(seen)>status['return_after_ns']>status['initial_visual_stamp_ns']
                and all(any(r['stamp_ns']==s and r['base_visible'] for r in rows) for s in seen),
            'measured_correction_applied':np.allclose(status['before_return_map'],status['initial_map']) and
                abs(np.linalg.norm(np.subtract(status['target_map'],status['initial_map']))-correction)<1e-8 and correction<=.30,
            'stopped_facing_visible_front':len(after)>=8 and abs(after[-1]['x']-after[-6]['x'])<.008 and
                after[-1]['x']<tag[0] and after[-1].get('beam_deg',99)<1.,
            'camera_scene_coverage':sum(r['scene_stamp_ns'] is not None for r in rows)>=.97*len(rows)
                and len(rows)/max(len(set(n.pairs['base'])|set(n.pairs['head'])),1)>.95,
        }.items(): self.check(name,passed)

    def close(self):
        if self.frozen: signal_owned(self.frozen,signal.SIGCONT)
        survivors=[]
        if self.launch and self.launch.poll() is None: survivors=cleanup(self.launch,tree_refs(self.launch.pid))
        self.n.close(); self.n.destroy_node(); self.log.close()
        self.result['events']=self.n.events
        self.check('owned_process_cleanup',not survivors,survivors)


def main():
    parser=argparse.ArgumentParser(); parser.add_argument('--case',choices=['lap','fault'],default='lap')
    mode=parser.parse_args().case
    out=STAGE/'artifacts/runs'/(time.strftime('%Y%m%d-%H%M%S')+'-'+mode+'-'+uuid.uuid4().hex[:5])
    out.mkdir(parents=True); print(out,flush=True); rclpy.init(args=[])
    trial=Trial(out,mode)
    def interrupt(*args): raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM,interrupt)
    try:
        try: trial.run()
        finally: trial.close()
        trial.result['success']=True
    except BaseException as e:
        trial.result['error']=str(e) or type(e).__name__; traceback.print_exc()
    finally:
        atomic_json(out/'result.json',trial.result)
        if rclpy.ok(): rclpy.shutdown()
    print(mode,'pass=',trial.result['success'],flush=True)
    if not trial.result['success']: return 1
    if mode=='lap':
        from lighting_memory_orbit.render import render
        render(out)
    return 0


if __name__=='__main__': sys.exit(main())
