"""Record all RGB exposures and the independent simulation measurements needed for scoring."""
from bisect import bisect_left
import json
import math
from pathlib import Path
import cv2
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from lighting_aim_interfaces.msg import AimStatus
from lighting_tag_perception.geometry import transform_matrix
from lighting_person_detection.config import CAMERA, ROOT
from lighting_person_detection.detection_node import bgr_image
from lighting_person_detection.measurement import hit_for_box, model_hull, projected_box, viewpoint
from lighting_person_detection.world import participant_pose
import yaml


def stamp(m):
    return m.header.stamp.sec*10**9 + m.header.stamp.nanosec


class Series:
    def __init__(self, data):
        self.data=data
        self.times=sorted(data)

    def at(self,t,pose=False,fresh_ns=150_000_000):
        i=bisect_left(self.times,t)
        if i<len(self.times) and self.times[i]==t: return self.data[t]
        if i==0 or i==len(self.times): raise ValueError(f'Truth does not bracket exposure {t}')
        lo,hi=self.times[i-1:i+1]
        if hi-lo>fresh_ns: raise ValueError(f'Missing truth for {t}; interval {hi-lo}')
        u=(t-lo)/(hi-lo)
        a,b=self.data[lo],self.data[hi]
        if not pose: return a+u*(b-a)
        m=np.eye(4)
        m[:3,3]=a[:3,3]+u*(b[:3,3]-a[:3,3])
        m[:3,:3]=Slerp([0.,1.],Rotation.from_matrix([a[:3,:3],b[:3,:3]]))(u).as_matrix()
        return m


class Observer(Node):
    subject_hull = staticmethod(model_hull)

    def __init__(self,out):
        super().__init__('person_experiment_observer')
        self.set_parameters([Parameter('use_sim_time',value=True)])
        self.out=Path(out)
        self.base={}; self.person={}; self.body={}; self.joints={}; self.detections={}
        self.images={}; self.scenes={}; self.writers={}
        self.info=self.aim=None
        self.status={}; self.events=[]; self.frames_seen=0; self.record=False
        self.person_frames=set()
        self.k_optical=Rotation.from_euler('xyz',[-math.pi/2,0,-math.pi/2]).as_matrix()
        cfg=yaml.safe_load((ROOT/'stage_07c_dual_gimbal/config/camera_gimbal.yaml').read_text())
        self.mount=cfg['mount']
        durable=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        camera_qos=QoSProfile(depth=30,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(TFMessage,'/sim/ground_truth', self.robot_truth, 50)
        self.create_subscription(TFMessage,'/model/participant/pose', self.person_truth, 50)
        self.create_subscription(JointState,'/joint_states',self.joint_state,30)
        self.create_subscription(String,'/person/course',self.course,durable)
        self.create_subscription(AimStatus,'/camera_gimbal/status',lambda m:setattr(self,'aim',m),durable)
        self.create_subscription(Image,'/base_camera/vision/image',lambda m:self.image('camera',m),camera_qos)
        self.create_subscription(Image,'/orbit360/scene',lambda m:self.image('scene',m),camera_qos)
        self.create_subscription(CameraInfo,'/base_camera/vision/camera_info',lambda m:setattr(self,'info',m),qos_profile_sensor_data)
        self.create_subscription(String,'/person/detections',self.on_detection,50)

    def course(self,m):
        self.status=json.loads(m.data)
        if not self.events or self.events[-1]['phase']!=self.status['phase']:
            self.events.append(self.status.copy())
            print('Course',self.status['phase'],round(self.status['stamp_ns']/1e9,2),self.status['reason'],flush=True)

    def robot_truth(self,m):
        for tr in m.transforms:
            if tr.child_frame_id=='lighting_robot':
                self.base[stamp(tr)]=transform_matrix(tr.transform)

    def person_truth(self,m):
        for tr in m.transforms:
            pair=(tr.header.frame_id,tr.child_frame_id)
            self.person_frames.add(pair)
            child=tr.child_frame_id.split('::')[-1].split('/')[-1]
            if child=='participant': self.person[stamp(tr)]=transform_matrix(tr.transform)
            if child=='body': self.body[stamp(tr)]=transform_matrix(tr.transform)

    def body_world_latest(self):
        if not self.body or not self.person: return None
        return self.person[max(self.person)]@self.body[max(self.body)]

    def joint_state(self,m):
        q=dict(zip(m.name,m.position))
        if 'camera_pan_joint' in q and 'camera_tilt_joint' in q:
            self.joints[stamp(m)]=np.array([q['camera_pan_joint'],q['camera_tilt_joint']])

    def on_detection(self,m):
        d=json.loads(m.data)
        self.detections[d['stamp_ns']]=d

    def image(self,name,m):
        if name=='camera': self.frames_seen+=1
        if not self.record: return
        index=self.images if name=='camera' else self.scenes
        at=stamp(m)
        if at in index: return
        if name not in self.writers:
            self.writers[name]=cv2.VideoWriter(str(self.out/(name+'.avi')),cv2.VideoWriter_fourcc(*'MJPG'),
                float(CAMERA['rate'] if name=='camera' else 5),(m.width,m.height))
            if not self.writers[name].isOpened(): raise RuntimeError('Cannot record '+name)
        index[at]=len(index)
        self.writers[name].write(bgr_image(m))

    def measurements(self, ranges, expected_xy=None):
        base, person, body, joints=map(Series,(self.base,self.person,self.body,self.joints))
        xs=sorted(self.images)
        scene_times=sorted(self.scenes)
        hull=self.subject_hull()
        result={}
        for case,(start,end) in ranges.items():
            rows=[]
            for t in [s for s in xs if start<=s<end]:
                if t not in self.detections: raise ValueError(f'YOLO did not process RGB exposure {t}')
                b=base.at(t,pose=True); actor=person.at(t,pose=True)@body.at(t,pose=True)
                q=joints.at(t)
                rel=np.eye(4)
                rel[:3,:3]=Rotation.from_euler('Z',q[0]).as_matrix()@Rotation.from_euler('y',-q[1]).as_matrix()@self.k_optical
                rel[:3,3]=self.mount
                optical=b@rel
                angle=math.atan2(*(optical[:2,3]-actor[:2,3])[::-1])-math.atan2(actor[1,0],actor[0,0])
                view_deg=math.degrees(math.atan2(math.sin(angle),math.cos(angle)))
                box=projected_box(hull,actor,optical,self.info.k,self.info.width,self.info.height)
                d=self.detections[t]
                if d['frame']!='base_camera_optical_frame' or (d['width'],d['height'])!=(self.info.width,self.info.height):
                    raise ValueError('RGB source or calibration changed')
                candidate,overlap,hit=hit_for_box(d['candidates'],box)
                s=bisect_left(scene_times,t)
                near=min(scene_times[max(0,s-1):s+1],key=lambda a:abs(a-t))
                if abs(near-t)>155_000_000: raise ValueError(f'Missing scene image near {t}')
                rows.append(dict(case=case,stamp_ns=t, camera_index=self.images[t],scene_index=self.scenes[near],
                    scene_dt_ms=(near-t)/1e6,view_deg=view_deg,view=viewpoint(view_deg),hit=bool(hit),
                    truth_box=box.round(2).tolist(),candidates=d['candidates'],score=candidate['score'] if candidate else None,
                    iou=round(overlap,5),inference_ms=round(d['inference_ms'],3),base_xy=b[:2,3].tolist(),
                    base_yaw=math.atan2(b[1,0],b[0,0]),body_xy=actor[:2,3].tolist(),body_yaw=math.atan2(actor[1,0],actor[0,0]),
                    camera_pan_rad=float(q[0]),camera_tilt_rad=float(q[1])))
            result[case]=rows
        self.validate_subject_path(result,expected_xy)
        return result

    def validate_subject_path(self,result,expected_xy):
        expected_xy = participant_pose()[:2] if expected_xy is None else expected_xy
        if any(np.linalg.norm(np.array(r['body_xy'])-expected_xy)>.015 for rows in result.values() for r in rows):
            raise ValueError('Unexpected world/participant pose chain')

    def close(self):
        for w in self.writers.values(): w.release()
