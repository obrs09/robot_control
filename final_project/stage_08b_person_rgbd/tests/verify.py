"""Run sequential RGB-D trials via normal ROS entry points; ground truth is observer-only."""
import argparse
import csv
import json
import math
from pathlib import Path
import re
import signal
import sys
import time
import traceback
import uuid

import numpy as np
import psutil
import rclpy
from lighting_evaluation.processes import alive,atomic_json,signal_owned
from lighting_person_detection.config import CAMERA,EXPERIMENT
from lighting_person_detection.measurement import metrics,signed_sweep
from lighting_person_rgbd.config import CFG,STAGE
from observer_rgbd import RGBDObserver
from experiment import Trial


def errors(rows,key):
    a=np.asarray([r[key] for r in rows if key in r],dtype=float)
    if not len(a) or not np.isfinite(a).all(): raise ValueError(f'Incomplete {key} measurements')
    return dict(n=len(a),mean=float(a.mean()),rms=float(np.sqrt(np.mean(a*a))),
                p95=float(np.percentile(a,95)),peak=float(a.max()))


class RGBDTrial(Trial):
    orbit_timeout_s=420
    def __init__(self,out,xy):
        self.xy=xy
        super().__init__(out,RGBDObserver,STAGE,[f'subject_x:={xy[0]}',f'subject_y:={xy[1]}'])
        self.result.update(stage='8B',observer_fixture_xy=xy,rgbd_settings=CFG)
        self.result['config']={k:EXPERIMENT[k] for k in ('radius_m','speed_mps','turn_rate_rps','score_threshold')}

    def run(self):
        self.start_simulation()
        n=self.node
        self.wait(lambda:n.lamp and n.lamp.valid and n.lamp.pointing_error_rad<.035 and
                  sum(m['valid'] for m in n.rgbd.values())>=7,20,'measured camera and lamp alignment')
        subs=lambda name:{t for t,_ in n.get_subscriber_names_and_types_by_node(name,'/')}
        local=subs('rgbd_person_localizer'); nav=subs('measured_person_course')
        self.check('depth_and_rgb_required',{'/person/detections','/base_camera/depth/image_raw',
            '/base_camera/depth/camera_info','/base_camera/vision/camera_info','/tf'} <= local)
        self.check('measured_position_controls_both_gimbals_and_course',
            '/person/rgbd/position' in nav and '/orbit360/reference' in subs('camera_gimbal_servo')
            and '/orbit360/reference' in subs('aim_controller') and
            {p.node_name for p in n.get_publishers_info_by_topic('/orbit360/reference')}=={'measured_person_course'})
        self.check('truth_only_observed',all({p.node_name for p in n.get_subscriptions_info_by_topic(t)}=={n.get_name()}
            for t in ('/sim/ground_truth','/model/participant/pose','/orbit360/scene')))
        self.check('marked_center_node_absent','person_view_course' not in n.get_node_names())
        ranges=self.run_motions()
        groups=n.measured_rows(ranges,self.xy)
        with (self.out/'frames.jsonl').open('w') as f:
            for rows in groups.values():
                for r in rows: f.write(json.dumps(r,allow_nan=False)+'\n')
        self.result['landmark_z_model_m']=n.reference_height
        self.result['motions']={}
        period=round(1e9/CAMERA['rate'])
        for case,rows in groups.items():
            m=self.result['motions'][case]={}
            start,end=ranges[case]
            self.check(case+'_exposures',len(rows)>=math.floor((end-start)/period) and
                       rows[0]['stamp_ns']-start<period+2_000_000 and end-rows[-1]['stamp_ns']<=period+2_000_000)
            m['detection']=metrics(rows,period)
            m['localization_coverage']=sum(r['valid'] for r in rows)/len(rows)
            m['frames']=len(rows)
            for field in ('position_cm','control_position_cm','horizontal_cm','lamp_deg','camera_deg'):
                m[field]=errors(rows,field)
            b=np.array([r['base_xy'] for r in rows]); actor=np.array([r['body_xy'] for r in rows])
            offset=b-actor; radius=np.linalg.norm(offset,axis=1)
            m.update(robot_sweep_deg=signed_sweep(np.arctan2(offset[:,1],offset[:,0])),
                person_sweep_deg=signed_sweep([r['body_yaw'] for r in rows]),radius_range_m=[float(radius.min()),float(radius.max())],
                closure_cm=float(np.linalg.norm(b[-1]-b[0])*100),view_errors={})
            for view in ('front','side','back'):
                subset=[r for r in rows if r['view']==view]
                m['view_errors'][view]={k:errors(subset,k) for k in ('position_cm','lamp_deg','camera_deg')}
            self.check(case+'_synchronized_estimates',m['localization_coverage']>=.98 and
                       all(r['rgb_depth_dt_ns']==0 for r in rows if r['valid']))
            self.check(case+'_position',m['position_cm']['p95']<18 and m['position_cm']['peak']<30,m['position_cm'])
            self.check(case+'_continuous_framing_and_light',all(r['control_valid'] for r in rows) and
                       all(m[k]['p95']<4 and m[k]['peak']<7 for k in ('camera_deg','lamp_deg')))
            if case=='person_turn':
                self.check('actual_person_turn',np.max(np.ptp(b,axis=0))<.015 and self.result['person_turn_stop_trigger_deg']>=360
                           and m['person_sweep_deg']>356.)
            else:
                lock=n.status['lock_stamps']; measured=[n.rgbd[t]['point_map'] for t in lock]
                self.check('circle_center_from_distinct_rgbd_exposures',len(set(lock))>=5 and
                           np.allclose(np.median(measured,axis=0),n.status['orbit_center'],atol=1e-7))
                m['locked_center_map']=n.status['orbit_center']
                m['locked_center_error_cm']=errors(rows,'orbit_center_error_cm')
                self.check('one_physical_lap',358<m['robot_sweep_deg']<362 and m['closure_cm']<17 and
                           np.max(abs(radius-EXPERIMENT['radius_m']))<.20 and abs(m['person_sweep_deg'])<.25
                           and np.max(np.ptp(actor,axis=0))<.01)
            print(case, 'frames',len(rows),'position RMS (cm)',round(m['position_cm']['rms'],2),
                  'lamp RMS (deg)',round(m['lamp_deg']['rms'],2),flush=True)
        with (self.out/'tracking_errors.csv').open('w',newline='') as f:
            wr=csv.writer(f)
            wr.writerow(['experiment','view','metric','samples','mean','rms','p95','max'])
            for case,m in self.result['motions'].items():
                for view,stats in [('all',m),*m['view_errors'].items()]:
                    for k in ('position_cm','lamp_deg','camera_deg'):
                        wr.writerow([case,view,k,*[stats[k][s] for s in ('n','mean','rms','p95','peak')]])

    def quiesce(self,refs):
        # Stop this launch's paused render server first. Fortress bridges can still
        # have callbacks on transport threads even after receiving the pause reply.
        log=(self.out/'simulation.log').read_text(errors='replace')
        started=re.search(r'\[ign-\d+\]: process started with pid \[(\d+)\]',log)
        if not started: return
        server=next((r for r in refs if r['pid']==int(started[1])),None)
        if server is None or not alive(server): return
        process=psutil.Process(server['pid'])
        signal_owned(server,signal.SIGINT)
        try: process.wait(timeout=6)
        except psutil.TimeoutExpired: return
        self.result['renderer_stopped_before_bridges']=True

    def close(self):
        n=self.node
        self.result['rgbd_reasons']={}
        for r in n.rgbd.values():
            key=r.get('reason','valid')
            self.result['rgbd_reasons'][key]=self.result['rgbd_reasons'].get(key,0)+1
        super().close()


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--subject-x',type=float,default=2.92); p.add_argument('--subject-y',type=float,default=-.42)
    a=p.parse_args()
    out=STAGE/'artifacts/runs'/(time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6]); out.mkdir(parents=True)
    print(out,flush=True)
    rclpy.init(args=[]); trial=RGBDTrial(out,[a.subject_x,a.subject_y])
    def interrupt(*args): raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM,interrupt)
    try:
        try: trial.run()
        finally: trial.close()
        trial.result['success']=True
    except BaseException as exc:
        trial.result['error']=str(exc) or type(exc).__name__; traceback.print_exc()
    finally:
        atomic_json(out/'result.json',trial.result)
        if rclpy.ok(): rclpy.shutdown()
    if not trial.result['success']: return 1
    from lighting_person_rgbd.render import render
    render(out)
    return 0


if __name__=='__main__': sys.exit(main())
