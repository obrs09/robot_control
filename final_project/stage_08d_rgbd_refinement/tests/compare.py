"""Re-run the original and refined localizers in separate, otherwise identical simulations."""
import argparse
import csv
import hashlib
import json
import math
import signal
import sys
import time
import traceback
import uuid
from pathlib import Path
import numpy as np
import rclpy
from lighting_evaluation.processes import atomic_json
from lighting_person_follow.config import FOLLOW,STAGE as WALK_STAGE
from lighting_person_follow.walk import DURATION
from lighting_rgbd_refinement.config import PROFILE_FILE,STAGE

sys.path.insert(0,str(WALK_STAGE/'tests'))
from run_trials import FollowTrial,METRICS
from observer_follow import FollowObserver

MODES=('baseline','optimized')


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


class ComparisonObserver(FollowObserver):
    def follow_rows(self,case,start,end):
        rows=super().follow_rows(case,start,end)
        for r in rows:
            if not r['valid']: continue
            obs=self.rgbd[r['stamp_ns']]
            r['estimator_method']=obs.get('method','fixed_surface_offset')
            r['measured_distance_bias_cm']=100*(math.dist(r['measured_xyz'][:2],r['base_xy'])-r['distance_m'])
            if 'profile_distance' in obs:
                r['profile_distance']=obs['profile_distance']
                r['correction_camera_m']=obs['correction_camera_m']
        return rows


class ComparisonTrial(FollowTrial):
    def __init__(self,out,case,mode):
        super().__init__(out,case,stage=STAGE,launch_args=[f'estimator:={mode}'],observer_class=ComparisonObserver)
        self.mode=mode
        self.result.update(stage='8D',estimator=mode,profile_sha256=digest(PROFILE_FILE) if mode=='optimized' else None)
        self.result['shared_files_sha256']={str(p.relative_to(STAGE.parent)):digest(p) for p in [
            WALK_STAGE/'config/follow.yaml',WALK_STAGE/'lighting_person_follow/control.py',
            WALK_STAGE/'lighting_person_follow/follower.py',WALK_STAGE/'lighting_person_follow/walk.py',
            WALK_STAGE/'lighting_person_follow/fixture.py',WALK_STAGE/'lighting_person_follow/world.py',
            STAGE.parent/'stage_08b_person_rgbd/config/rgbd.yaml',
            STAGE.parent/'stage_08a_person_detection/config/weights.sha256']}

    def run(self):
        super().run()
        rows=read_rows(self.out)
        wanted='torso_profile' if self.mode=='optimized' else 'fixed_surface_offset'
        valid=[r for r in rows if r['valid']]
        self.check('estimator_was_active',all(r['estimator_method']==wanted for r in valid))
        allowed={'/clock','/parameter_events','/tf','/tf_static','/person/detections','/base_camera/depth/image_raw',
                 '/base_camera/vision/camera_info','/base_camera/depth/camera_info'}
        actual={k for k,_ in self.node.get_subscriber_names_and_types_by_node('rgbd_person_localizer','/')}
        self.check('localizer_uses_only_observations',actual<=allowed and
                   {'/person/detections','/base_camera/depth/image_raw','/tf'}<=actual,sorted(actual))
        self.result['signed_distance_bias_cm']=float(np.mean([r['signed_distance_error_cm'] for r in rows]))
        self.result['perception_range_bias_cm']=float(np.mean([r['measured_distance_bias_cm'] for r in valid]))
        self.result['height_bias_cm']=float(np.mean([r['height_error_cm'] for r in valid]))
        self.result['landmark_z_above_floor_m']=self.node.reference_height


def read_rows(out):
    return [json.loads(line) for line in (out/'frames.jsonl').read_text().splitlines()]


def compare_case(root,case):
    results=[json.loads((root/mode/case/'result.json').read_text()) for mode in MODES]
    original,refined=results
    if not all(r['success'] for r in results): raise ValueError('Both experiments must complete')
    shared=('config','weights_sha256','shared_files_sha256','duration_s','landmark_z_above_floor_m')
    if any(original[k]!=refined[k] for k in shared): raise ValueError('Comparison conditions differ')
    rows=[read_rows(root/mode/case) for mode in MODES]
    t=np.arange(.1,DURATION[case]-.1,.1)
    tracks=[]
    for record in rows:
        if not all(r['setpoint_m']==FOLLOW['distance_m'] for r in record): raise ValueError('Follow distance changed')
        tracks.append(np.column_stack([np.interp(t,[r['time_s'] for r in record],[r['body_xy'][k] for r in record])
                                       for k in (0,1)]))
    path_diff=float(100*np.max(np.linalg.norm(tracks[0]-tracks[1],axis=1)))
    if path_diff>2.: raise ValueError(f'Fixture paths differ by {path_diff:.2f} cm')
    for r in results:
        if r['valid_rgbd_frames']!=r['frames']: raise ValueError('Missing estimates in paired trials')
    summary=dict(case=case,max_matched_route_difference_cm=path_diff,baseline=original,optimized=refined)
    summary['rms_reduction_percent']={k:100*(1-refined['errors'][k]['rms']/original['errors'][k]['rms'])
                                       for k in METRICS}
    # Bias is signed. A near-zero mean alone could hide oscillation, so also test RMS.
    if case=='straight' and (abs(refined['signed_distance_bias_cm'])>3.0 or
                             refined['errors']['distance_error_cm']['rms']>4.):
        raise ValueError('Straight-line spacing bias persists: '+str(refined['signed_distance_bias_cm']))
    if any(summary['rms_reduction_percent'][k]<=0 for k in ('distance_error_cm','position_cm','lamp_deg')):
        raise ValueError('An error metric did not improve: '+str(summary['rms_reduction_percent']))
    return summary


def publish(root,cases):
    from lighting_rgbd_refinement.render import render
    summaries={case:compare_case(root,case) for case in cases}
    dest=STAGE/'output'; dest.mkdir(exist_ok=True)
    for case,comparison in summaries.items():
        comparison['gif']=render(root,case)
        csv_name=case+'_comparison.csv'
        frame_name=case+'_frames.csv'
        with (root/csv_name).open('w',newline='') as f:
            w=csv.writer(f)
            w.writerow(['route','estimator','metric','samples','mean_absolute','rms','p95_absolute','peak_absolute'])
            for mode in MODES:
                for key in METRICS:
                    stats=comparison[mode]['errors'][key]
                    w.writerow([case,mode,key,*[stats[k] for k in ('n','mean','rms','p95','peak')]])
        keys=['time_s','stamp_ns','valid','hit','setpoint_m','distance_m','signed_distance_error_cm',
              'distance_error_cm','measured_distance_bias_cm','height_error_cm','position_cm','lamp_deg','camera_deg']
        with (root/frame_name).open('w',newline='') as f:
            writer=csv.DictWriter(f,['estimator',*keys],extrasaction='ignore')
            writer.writeheader()
            for mode in MODES:
                for row in read_rows(root/mode/case): writer.writerow(dict(row,estimator=mode))
        for name in [csv_name,frame_name,comparison['gif']['name']]:
            temporary=dest/(root.name+'-'+name+'.tmp')
            temporary.write_bytes((root/name).read_bytes()); temporary.replace(dest/name)
        atomic_json(dest/(case+'_result.json'),dict(run=root.name,**comparison))
    atomic_json(root/'comparison.json',summaries)
    print('Published compared routes',list(summaries),flush=True)


def main():
    p=argparse.ArgumentParser()
    p.add_argument('--case',choices=('both','straight','turn'),default='both')
    args=p.parse_args()
    if not PROFILE_FILE.is_file(): raise FileNotFoundError('Run scripts/calibrate.sh to create the torso profiles')
    root=STAGE/'artifacts/runs'/(time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6])
    print(root,flush=True)
    def interrupt(*_): raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM,interrupt)
    cases=list(DURATION) if args.case=='both' else [args.case]
    for case in cases:
        for mode in MODES:
            out=root/mode/case; out.mkdir(parents=True)
            print(mode,case,flush=True)
            rclpy.init(args=[]); trial=ComparisonTrial(out,case,mode)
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
    publish(root,cases)
    return 0


if __name__=='__main__': sys.exit(main())
