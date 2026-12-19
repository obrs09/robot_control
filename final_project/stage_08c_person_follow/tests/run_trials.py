"""Run two independent, headless Gazebo follow experiments and publish separate recordings."""
import argparse
import csv
import json
import math
import re
import signal
import sys
import time
import traceback
import uuid
from pathlib import Path
import numpy as np
import psutil
import rclpy
from std_srvs.srv import Trigger
from lighting_evaluation.processes import alive,atomic_json,signal_owned
from lighting_person_detection.measurement import metrics,signed_sweep
from lighting_person_follow.config import FOLLOW,STAGE
from lighting_person_follow.walk import DURATION,LEAD_S,ARC_S

sys.path.insert(0,str(STAGE.parent/'stage_08b_person_rgbd/tests'))
from verify import RGBDTrial,Trial,errors
from observer_follow import FollowObserver

METRICS=('distance_error_cm','position_cm','lamp_deg','camera_deg')


class FollowTrial(RGBDTrial):
    def __init__(self,out,case,stage=STAGE,launch_args=(),observer_class=FollowObserver):
        self.automatic=case=='straight'
        Trial.__init__(self,out,observer_class,stage,[f'walk:={case}',f'auto_walk:={str(self.automatic).lower()}',*launch_args])
        self.node.record=self.automatic
        self.case=case
        self.result.update(stage='8C',case=case,config=FOLLOW)
        self.walk=self.node.create_client(Trigger,'/person_fixture/start_walk')

    def exercise(self):
        n=self.node
        if self.automatic:
            self.wait(lambda:n.fixture.get('phase')=='walking',18,'automatic fixture start')
            self.check('automatic_walk_entry',n.fixture['case']==self.case)
        else:
            self.wait(lambda:self.walk.service_is_ready() and n.fixture.get('phase')=='waiting',12,'walking fixture')
            n.record=True
            self.hold(.7)
            future=self.walk.call_async(Trigger.Request())
            self.wait(future.done,8,'fixture start')
            self.check('manual_walk_entry',future.result().success,future.result().message)
        self.wait(lambda:n.fixture.get('phase')=='complete',140,self.case+' walk')
        start=n.fixture['start_ns']
        self.hold(1.7)
        n.record=False
        self.hold(.35)
        return start,start+round(DURATION[self.case]*1e9)

    def run(self):
        self.start_simulation()
        n=self.node
        self.wait(lambda:n.lamp and n.lamp.valid and n.lamp.pointing_error_rad<.04 and n.aim.valid,30,'two tracking axes')
        follower='rgbd_person_follower'
        subs=lambda name:{k for k,_ in n.get_subscriber_names_and_types_by_node(name,'/')}
        def sources(topic): return {p.node_name for p in n.get_publishers_info_by_topic(topic)}
        self.check('follower_inputs',subs(follower)-{'/parameter_events'}=={'/clock','/person/rgbd/position',
            '/orbit360/map_pose','/control/emergency_stopped','/navigation/status'},sorted(subs(follower)))
        self.check('rgbd_controls_motion_and_aim',sources('/person/rgbd/position')=={'rgbd_person_localizer'}
            and sources('/base/selected_cmd_vel')=={follower} and sources('/orbit360/reference')=={follower}
            and all('/orbit360/reference' in subs(k) for k in ('aim_controller','camera_gimbal_servo')))
        self.check('independent_truth',all({p.node_name for p in n.get_subscriptions_info_by_topic(t)}=={n.get_name()}
              for t in ('/sim/ground_truth','/model/participant/pose','/orbit360/scene')))
        self.hold(1.)
        print('Following',self.case,'walk',flush=True)
        start,end=self.exercise()
        self.result['interval_ns']=[start,end]
        rows=n.follow_rows(self.case,start,end)
        with (self.out/'frames.jsonl').open('w') as f:
            for row in rows: f.write(json.dumps(row,allow_nan=False)+'\n')
        with (self.out/'frames.csv').open('w',newline='') as f:
            keys=['time_s','stamp_ns','valid','hit','distance_m','setpoint_m','signed_distance_error_cm',*METRICS]
            writer=csv.DictWriter(f,keys,extrasaction='ignore')
            writer.writeheader(); writer.writerows(rows)
        period=100_000_000
        self.result['detection']=metrics(rows,period)['all']
        self.check('no_missing_exposures',len(rows)>=math.floor((end-start)/period) and
            rows[0]['stamp_ns']-start<=period+2_000_000 and end-rows[-1]['stamp_ns']<=period+2_000_000)
        self.result['valid_rgbd_frames']=sum(r['valid'] for r in rows)
        self.check('synchronization_and_freshness',self.result['valid_rgbd_frames']/len(rows)>=.98 and
            all(r['control_valid'] and -.05<=r['measurement_age_s']<FOLLOW['stale_s'] and
                (not r['valid'] or r['rgb_depth_dt_ns']==0) for r in rows))
        self.result['errors']={k:errors(rows,k) for k in METRICS}
        for key,limit in [('distance_error_cm',28),('position_cm',22),('lamp_deg',6),('camera_deg',6)]:
            self.check(key+'_p95',self.result['errors'][key]['p95']<limit,self.result['errors'][key]['p95'])
        human=np.array([r['body_xy'] for r in rows]); base=np.array([r['base_xy'] for r in rows])
        extent=lambda v:float(np.linalg.norm(np.diff(v,axis=0),axis=1).sum())
        d=[r['distance_m'] for r in rows]
        self.result.update(frames=len(rows),duration_s=(end-start)/1e9,distance_range_m=[min(d),max(d)],
            mean_distance_m=float(np.mean(d)),human_path_m=extent(human),robot_path_m=extent(base),
            human_turn_deg=signed_sweep([r['body_yaw'] for r in rows]),robot_turn_deg=signed_sweep([r['base_yaw'] for r in rows]),
            gait_range_rad={k:float(np.ptp([r[k+'_rad'] for r in rows])) for k in ('left_leg','right_leg')})
        self.check('walking_gait_and_translation',self.result['human_path_m']>3 and
            min(self.result['gait_range_rad'].values())>.21 and self.result['robot_path_m']>2.)
        if self.case=='straight':
            self.check('actual_straight',np.ptp(human[:,1])<.045 and abs(self.result['human_turn_deg'])<1.5)
        else:
            self.check('actual_corner',86<self.result['human_turn_deg']<94 and np.ptp(human[:,1])>2.6
                       and self.result['robot_turn_deg']>34 and base[-1,1]-base[0,1]>.7)
            curve=[r for r in rows if LEAD_S<=r['time_s']<LEAD_S+ARC_S]
            self.result['curve_errors']={k:errors(curve,k) for k in METRICS}
        print(self.case,'metrics',self.result['errors'],flush=True)

    def quiesce(self,refs):
        # The world is paused. Leave ROS launch time to reap each exited child before
        # broadcasting shutdown to the rest of the graph.
        log=(self.out/'simulation.log').read_text(errors='replace')
        starts=re.findall(r'\[((?:walking_fixture|parameter_bridge)-\d+)\]: process started with pid \[(\d+)\]',log)
        owned={r['pid']:r for r in refs}
        exited=[]
        for name,number in sorted(starts, key=lambda item:(not item[0].startswith('walking_fixture'),item[0])):
            ref=owned.get(int(number))
            if not ref or not alive(ref): continue
            process=psutil.Process(ref['pid'])
            signal_owned(ref,signal.SIGINT)
            try: process.wait(timeout=5)
            except psutil.TimeoutExpired: continue
            exited.append(name)
        if exited:
            time.sleep(1.)
        self.result['quiesced_nodes']=exited


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--case',choices=('both','straight','turn'),default='both')
    args=parser.parse_args()
    cases=DURATION if args.case=='both' else [args.case]
    root=STAGE/'artifacts/runs'/(time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6])
    print(root,flush=True)
    def interrupt(*_): raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM,interrupt)
    for case in cases:
        out=root/case
        out.mkdir(parents=True)
        rclpy.init(args=[])
        trial=FollowTrial(out,case)
        try:
            try: trial.run()
            finally: trial.close()
            trial.result['success']=True
        except BaseException as exc:
            trial.result['error']=str(exc) or type(exc).__name__
            traceback.print_exc()
        finally:
            atomic_json(out/'result.json',trial.result)
            if rclpy.ok(): rclpy.shutdown()
        if not trial.result['success']: return 1
    from lighting_person_follow.render import render
    for case in cases: render(root/case)
    return 0


if __name__=='__main__': sys.exit(main())
