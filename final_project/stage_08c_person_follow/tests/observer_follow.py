import math
import json
from bisect import bisect_right
import numpy as np
from rclpy.qos import DurabilityPolicy,QoSProfile
from std_msgs.msg import String
from lighting_tag_perception.geometry import transform_matrix
from lighting_person_follow.walk import path
from lighting_person_follow.world import START_XY
from observer_rgbd import RGBDObserver,Series,stamp


class FollowObserver(RGBDObserver):
    def __init__(self,out):
        super().__init__(out)
        self.leg_poses={'left_leg':{},'right_leg':{}}
        self.walk_start=None
        self.fixture={}
        self.create_subscription(String,'/person_fixture/walk_status',self.fixture_state,
                                 QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def fixture_state(self,msg):
        self.fixture=json.loads(msg.data)

    def person_truth(self,msg):
        super().person_truth(msg)
        for tr in msg.transforms:
            child=tr.child_frame_id.split('::')[-1].split('/')[-1]
            if child in self.leg_poses:
                self.leg_poses[child][stamp(tr)]=transform_matrix(tr.transform)

    def validate_subject_path(self,groups,expected_xy):
        for case,rows in groups.items():
            for row in rows:
                elapsed=(row['stamp_ns']-self.walk_start)/1e9
                planned,_=path(case,elapsed)
                error=np.linalg.norm(np.array(START_XY)+planned[:2]-row['body_xy'])
                if error>.075:
                    raise ValueError(f'{case} walking fixture departed from its trajectory by {error:.3f} m')

    def follow_rows(self,case,start,end):
        self.walk_start=start
        rows=self.measured_rows({case:(start,end)},None)[case]
        body=Series(self.body)
        legs={k:Series(v) for k,v in self.leg_poses.items()}
        times=sorted(self.states)
        for r in rows:
            t=r['stamp_ns']
            d=np.linalg.norm(np.array(r['body_xy'])-r['base_xy'])
            state=self.states[times[bisect_right(times,t)-1]]
            r['time_s']=(t-start)/1e9
            r['distance_m']=float(d)
            r['setpoint_m']=state['distance_m']
            r['signed_distance_error_cm']=float((d-state['distance_m'])*100)
            r['distance_error_cm']=abs(r['signed_distance_error_cm'])
            r['command_mps']=state['linear_mps']
            r['command_rps']=state['angular_rps']
            r['measurement_age_s']=(t-r['last_control_image_ns'])/1e9
            rotation=body.at(t,pose=True)[:3,:3]
            for name,series in legs.items():
                relative=rotation.T@series.at(t,pose=True)[:3,:3]
                r[name+'_rad']=math.atan2(relative[0,2],relative[2,2])
        return rows
