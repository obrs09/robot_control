"""Fit view profiles from one turn of a stationary fixture, validate on its second turn."""
import json
import math
from pathlib import Path
import signal
import sys
import time
import traceback
import uuid
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import Float64
from lighting_evaluation.processes import atomic_json
from lighting_person_detection.measurement import model_hull
from lighting_person_rgbd.config import CFG
from lighting_rgbd_refinement.config import STAGE,PROFILE_FILE
from lighting_rgbd_refinement.profiles import BANDS,TorsoProfiles

sys.path.insert(0,str(STAGE.parent/'stage_08b_person_rgbd/tests'))
from verify import RGBDTrial,Trial
from observer_rgbd import RGBDObserver,Series


def fit(samples):
    grouped=[[] for _ in range(36)]
    for s in samples:
        b=int((s['view_deg']+180)%360//10)
        grouped[b].append(s)
    if min(map(len,grouped))<3: raise ValueError('view coverage incomplete')
    def med(field):
        return np.array([np.median([s[field] for s in group],axis=0) for group in grouped])
    descriptors=med('descriptor')
    spread=np.percentile(descriptors,75,axis=0)-np.percentile(descriptors,25,axis=0)
    return dict(format=1,bands=BANDS,descriptors=descriptors.round(7).tolist(),
                offset_per_height=med('offset_per_height').round(7).tolist(),
                scale=np.maximum(spread,.012).round(7).tolist(),max_profile_distance=1.65,
                calibration_method='one stationary rotation, 36 ten-degree bins',training_frames=len(samples))


class Capture(RGBDTrial):
    def __init__(self,out):
        Trial.__init__(self,out,RGBDObserver,STAGE,['estimator:=calibration'])
        self.result.update(stage='8D_calibration')

    def run(self):
        self.start_simulation()
        n=self.node
        self.wait(lambda:self.turn.get_subscription_count()>0,10,'turn bridge')
        self.hold(.5)
        def yaw():
            b=n.body_world_latest()
            return math.atan2(b[1,0],b[0,0])
        last=yaw(); progress=0.; edges=[max(n.body)]
        self.turn.publish(Float64(data=.36))
        for lap in (1,2):
            def done():
                nonlocal last,progress
                current=yaw()
                progress+=math.atan2(math.sin(current-last),math.cos(current-last))
                last=current
                return progress>=lap*math.tau
            self.wait(done,100,'calibration rotation')
            edges.append(max(n.body))
        self.turn.publish(Float64(data=0.)); self.hold(.6)
        base,body=Series(n.person),Series(n.body)
        zs=model_hull()[:,2]
        z=zs.min()+CFG['height_fraction']*np.ptp(zs)
        geometry=Path(get_package_share_directory('lighting_description'))/'config/robot.yaml'
        map_origin=np.array([0.,0.,yaml.safe_load(geometry.read_text())['base_height']])
        turns=[[],[]]
        for t,obs in sorted(n.rgbd.items()):
            if not (edges[0]<=t<edges[2]) or not obs['valid']: continue
            actor=base.at(t,pose=True)@body.at(t,pose=True)
            truth=actor[:3,3]+actor[:3,2]*z-map_origin
            diff=truth-np.asarray(obs['point_map'])
            ux,uy=obs['radial']
            offset=np.array([ux*diff[0]+uy*diff[1],-uy*diff[0]+ux*diff[1],diff[2]])
            toward=np.array(obs['origin_xy'])-truth[:2]
            heading=math.atan2(actor[1,0],actor[0,0])
            angle=math.degrees(math.atan2(toward[1],toward[0])-heading)
            height=obs['standing_height_m']
            turns[int(t>=edges[1])].append(dict(stamp_ns=t,view_deg=(angle+180)%360-180,
                descriptor=obs['descriptor'],height=height,offset_per_height=(offset/height).tolist()))
        profile=fit(turns[0]); matcher=TorsoProfiles(profile)
        self.check('two_independent_turns',min(map(len,turns))>160)
        before=[]; after=[]
        for s in turns[1]:
            d,_=matcher.correction(np.asarray(s['descriptor']))
            expected=np.asarray(s['offset_per_height'])
            before.append(np.linalg.norm(expected)*s['height'])
            after.append(np.linalg.norm(expected-d)*s['height'])
        rms=lambda a:float(100*np.sqrt(np.mean(np.square(a))))
        self.result.update(training_frames=len(turns[0]),validation_frames=len(turns[1]),
                           held_out_rms_cm=[rms(before),rms(after)])
        self.check('held_out_turn_improves',rms(after)<.60*rms(before),self.result['held_out_rms_cm'])
        profile.update(calibration_run=self.out.name,held_out_rms_cm=self.result['held_out_rms_cm'])
        atomic_json(self.out/'profiles.json',profile)
        print('Independent calibration rotation RMS cm',self.result['held_out_rms_cm'],flush=True)


def main():
    out=STAGE/'artifacts/calibration'/(time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex[:6])
    out.mkdir(parents=True)
    print(out,flush=True)
    rclpy.init(args=[]); trial=Capture(out)
    def interrupt(*_): raise KeyboardInterrupt()
    signal.signal(signal.SIGTERM,interrupt)
    try:
        try: trial.run()
        finally: trial.close()
        trial.result['success']=True
    except BaseException as error:
        trial.result['error']=str(error); traceback.print_exc()
    finally:
        atomic_json(out/'result.json',trial.result)
        if rclpy.ok(): rclpy.shutdown()
    if not trial.result['success']: return 1
    PROFILE_FILE.parent.mkdir(exist_ok=True)
    atomic_json(PROFILE_FILE,json.loads((out/'profiles.json').read_text()))
    return 0


if __name__=='__main__': sys.exit(main())
