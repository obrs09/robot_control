"""Run both motions in order, measuring every camera exposure, without creating viewers."""
import csv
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

import numpy as np
import psutil
import rclpy
from std_msgs.msg import Float64
from std_srvs.srv import Trigger
from lighting_evaluation.processes import atomic_json, cleanup, tree_refs
from lighting_person_detection.config import CAMERA, EXPERIMENT, STAGE
from lighting_person_detection.measurement import metrics, signed_sweep
from observer import Observer


class Trial:
    orbit_timeout_s = 240
    def __init__(self, out, observer_class=Observer, stage=STAGE, launch_args=()):
        self.out=out
        self.stage, self.launch_args = stage, launch_args
        self.node=observer_class(out)
        self.course=self.node.create_client(Trigger,'/person/start_orbit')
        self.turn=self.node.create_publisher(Float64,'/person_fixture/turn_rate',1)
        self.launch=None
        self.log=(out/'simulation.log').open('w')
        self.result=dict(success=False,checks={},config=EXPERIMENT,camera_hz=CAMERA['rate'],
            weights_sha256=(STAGE/'config/weights.sha256').read_text().strip(),model='YOLOX-Nano COCO 416',
            domain=os.environ['ROS_DOMAIN_ID'],partition=os.environ['IGN_PARTITION'])

    def wait(self, ready, timeout, label):
        deadline=time.monotonic()+timeout
        n=self.node
        while time.monotonic()<deadline:
            if ready(): return
            if self.launch.poll() is not None: raise RuntimeError('Simulation exited during '+label)
            if n.status.get('phase')=='stopped': raise RuntimeError('Course stopped: '+str(n.status))
            rclpy.spin_once(n,timeout_sec=.025)
        raise TimeoutError(f'{label}: {n.status}, frames={n.frames_seen}, detections={len(n.detections)}, '
                           f'person_frames={n.person_frames}, aim={n.aim.reason if n.aim else None}')

    def check(self,name,ok,detail=None):
        self.result['checks'][name]=dict(passed=bool(ok),detail=detail)
        if not ok: raise ValueError(name+': '+str(detail))

    def hold(self,seconds):
        end=self.node.get_clock().now().nanoseconds+int(seconds*1e9)
        self.wait(lambda:self.node.get_clock().now().nanoseconds>=end, max(10.,seconds*5),'settling')

    def run(self):
        self.start_simulation()
        ranges = self.run_motions()
        self.assess(ranges)

    def start_simulation(self, ready=None):
        n=self.node
        self.launch=subprocess.Popen(['bash',str(self.stage/'scripts/run_sim.sh'),'gui:=false',*self.launch_args],stdin=subprocess.DEVNULL,
                                      stdout=self.log,stderr=self.log,start_new_session=True)
        if ready is None:
            def ready():
                return (n.status.get('ready') and n.aim and n.aim.valid and n.aim.pointing_error_rad<.035
                        and n.body_world_latest() is not None and n.joints and n.info is not None and n.detections)
        self.wait(ready,90,'sensors, tracker and physical person pose')
        self.check('viewer_free',not any(p.name() in ('rviz2','Xephyr','gzclient') for p in psutil.Process(self.launch.pid).children(recursive=True)))
        self.check('only_rgb_drives_detection',
            '/base_camera/vision/image' in dict(n.get_subscriber_names_and_types_by_node('yolox_person_detector','/'))
            and all(k in ('/clock','/parameter_events','/base_camera/vision/image')
                    for k,_ in n.get_subscriber_names_and_types_by_node('yolox_person_detector','/')))
        self.check('7c_actual_chassis_gimbal',n.info.header.frame_id=='base_camera_optical_frame' and
                   {p.node_name for p in n.get_publishers_info_by_topic('/camera_gimbal_controller/joint_trajectory')}=={'camera_gimbal_servo'})
        self.check('no_tag_detectors',not any('apriltag' in s or 'target_tracker' in s for s in n.get_node_names()))
        self.check('localization_and_guard_drive', {p.node_name for p in n.get_publishers_info_by_topic('/orbit360/map_pose')}=={'room_localizer'}
                   and 'obstacle_guard' in {p.node_name for p in n.get_subscriptions_info_by_topic('/base/selected_cmd_vel')})
    def run_motions(self):
        n=self.node
        n.record=True
        self.hold(1.)
        self.wait(lambda:self.turn.get_subscription_count()>0,8,'fixture velocity bridge')
        start=n.get_clock().now().nanoseconds
        body=n.body_world_latest()
        initial=math.atan2(body[1,0],body[0,0])
        last=initial
        progress=0.
        self.turn.publish(Float64(data=EXPERIMENT['turn_rate_rps']))
        print('Person rotating at marked station',flush=True)
        def turned():
            nonlocal progress,last
            b=n.body_world_latest()
            angle=math.atan2(b[1,0],b[0,0])
            delta=math.atan2(math.sin(angle-last),math.cos(angle-last))
            progress+=delta
            last=angle
            return progress>=2*math.pi
        self.wait(turned,110,'person completes a physical revolution')
        self.result['person_turn_stop_trigger_deg']=math.degrees(progress)
        self.turn.publish(Float64(data=0.))
        spin_end=max(n.body)+1
        self.hold(1.2)
        self.wait(self.course.service_is_ready,8,'orbit service')
        future=self.course.call_async(Trigger.Request())
        self.wait(future.done,8,'orbit request')
        self.check('normal_orbit_service',future.result().success,future.result().message)
        self.wait(lambda:n.status['phase']=='complete',self.orbit_timeout_s,'physical vehicle lap')
        self.hold(1.2)
        n.record=False
        self.hold(.4)
        events={e['phase']:e['stamp_ns'] for e in n.events}
        ranges={'person_turn':(start,spin_end), 'vehicle_orbit':(events['orbit'], events['face'])}
        self.result['intervals_ns']=ranges
        return ranges

    def assess(self, ranges):
        n=self.node
        groups=n.measurements(ranges)
        self.result['motions']={}
        period=round(1e9/CAMERA['rate'])
        for case,rows in groups.items():
            self.check(case+'_complete_frame_coverage',len(rows)>=math.floor((ranges[case][1]-ranges[case][0])/period)
                       and bool(rows) and rows[0]['stamp_ns']-ranges[case][0]<period+2_000_000
                       and ranges[case][1]-rows[-1]['stamp_ns']<=period+2_000_000,len(rows))
            stats=metrics(rows,period)
            b=np.array([r['base_xy'] for r in rows]); p=np.array([r['body_xy'] for r in rows])
            rel=b-p
            theta=np.arctan2(rel[:,1],rel[:,0])
            radius=np.linalg.norm(rel,axis=1)
            motion=dict(detection=stats, person_sweep_deg=signed_sweep([r['body_yaw'] for r in rows]),
                        robot_sweep_deg=signed_sweep(theta), base_xy_span_m=np.ptp(b,axis=0).tolist(),
                        radius_range_m=[float(radius.min()),float(radius.max())],base_closure_m=float(np.linalg.norm(b[-1]-b[0])),
                        person_xy_span_m=np.ptp(p,axis=0).tolist(),
                        inference_median_ms=float(np.median([r['inference_ms'] for r in rows])),
                        inference_p95_ms=float(np.percentile([r['inference_ms'] for r in rows],95)),
                        processed_unmatched_frames=sum(bool(r['candidates']) and not r['hit'] for r in rows))
            self.result['motions'][case]=motion
            if case=='person_turn':
                self.check('person_alone_turns',357.<motion['person_sweep_deg']<362. and np.ptp(b,axis=0).max()<.015,motion['person_sweep_deg'])
            else:
                self.check('robot_orbits_stationary_person',358.<motion['robot_sweep_deg']<362. and
                           abs(motion['person_sweep_deg'])<.25 and np.ptp(p,axis=0).max()<.01 and
                           np.max(abs(radius-EXPERIMENT['radius_m']))<.13 and motion['base_closure_m']<.13,motion['robot_sweep_deg'])
            self.check(case+'_all_three_views',min(stats[k]['frames'] for k in ('front','side','back'))>=30)
        with (self.out/'frames.jsonl').open('w') as f:
            for rows in groups.values():
                for r in rows: f.write(json.dumps(r,allow_nan=False)+'\n')
        with (self.out/'detection_rates.csv').open('w',newline='') as f:
            writer=csv.writer(f)
            writer.writerow(['experiment','view','detected','total','detection_rate','longest_miss_s','longest_miss_frames'])
            for case,v in self.result['motions'].items():
                for view,s in v['detection'].items():
                    writer.writerow([case,view,s['hits'],s['frames'],s['rate'],s['longest_miss_s'],s['longest_miss_frames']])
        print(json.dumps(self.result['motions'],indent=1),flush=True)

    def quiesce(self,refs):
        pass

    def close(self):
        self.turn.publish(Float64(data=0.))
        survivors=[]
        if self.launch and self.launch.poll() is None:
            refs=tree_refs(self.launch.pid)
            # Quiesce the Fortress camera/LiDAR publishers before tearing down their ROS bridges.
            # This only affects the UUID-partitioned experiment world.
            try:
                pause=subprocess.run(['ign','service','-s','/world/orbit_room/control','--reqtype','ignition.msgs.WorldControl',
                    '--reptype','ignition.msgs.Boolean','--timeout','2000','--req','pause: true'],
                    capture_output=True,text=True,timeout=4)
                self.result['world_paused_for_shutdown']=pause.returncode==0 and 'true' in pause.stdout
                if self.result['world_paused_for_shutdown']:
                    time.sleep(.35)
                    self.quiesce(refs)
            except (OSError,subprocess.TimeoutExpired):
                self.result['world_paused_for_shutdown']=False
            finally:
                survivors=cleanup(self.launch,refs)
        self.node.close()
        self.result['course_events']=self.node.events
        self.node.destroy_node()
        self.log.close()
        self.check('owned_processes_exited',not survivors,survivors)


def main():
    out=STAGE/'artifacts/runs'/(time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6])
    out.mkdir(parents=True)
    print(out,flush=True)
    rclpy.init(args=[])
    t=Trial(out)
    def stop(*args): raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM,stop)
    try:
        try: t.run()
        finally: t.close()
        t.result['success']=True
    except BaseException as exc:
        t.result['error']=str(exc) or type(exc).__name__
        traceback.print_exc()
    finally:
        atomic_json(out/'result.json',t.result)
        if rclpy.ok(): rclpy.shutdown()
    if not t.result['success']: return 1
    from lighting_person_detection.render import render
    render(out)
    return 0


if __name__=='__main__': sys.exit(main())
