"""Synchronized observations for the 7A experiment. No actuator publishers."""
from collections import OrderedDict
import json
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener
from lighting_aim_interfaces.msg import AimStatus, MastStatus
from lighting_tracking_interfaces.msg import TagDetectionArray, TargetEstimate
from lighting_tag_perception.geometry import transform_matrix

CAMERAS=('base','head')
FRAMES={'base':'base_camera_optical_frame','head':'camera_optical_frame'}


def stamp(msg):
    return Time.from_msg(msg.header.stamp).nanoseconds


def put(cache,key,value,capacity=150):
    cache[key]=value
    while len(cache)>capacity: cache.popitem(last=False)


def pixel(k,p):
    return (float(k[0]*p[0]/p[2]+k[2]),float(k[4]*p[1]/p[2]+k[5]))


def independent_ray(world_light,target):
    origin,axis=world_light[:3,3],world_light[:3,0]
    ray=target-origin
    angle=np.degrees(np.arctan2(np.linalg.norm(np.cross(axis,ray)),np.dot(axis,ray)))
    if axis[0]<=1e-8: return float(angle),None
    distance=ray[0]/axis[0]
    error=np.linalg.norm(origin+distance*axis-target) if distance>0 else None
    return float(angle),float(error) if error is not None else None


class Recorder(Node):
    def __init__(self,out,world_target,target_id):
        super().__init__('stage7a_observer')
        self.set_parameters([Parameter('use_sim_time',value=True)])
        self.out,self.world_target,self.tag_id=Path(out),world_target,target_id
        self.tf=Buffer(); self.listener=TransformListener(self.tf,self)
        self.phase=None
        self.images={name:OrderedDict() for name in CAMERAS}
        self.tags={name:OrderedDict() for name in CAMERAS}
        self.info={}; self.target=None; self.mast=None; self.aim=None
        self.estimates=OrderedDict(); self.truth=OrderedDict()
        self.joints=OrderedDict(); self.states=OrderedDict(); self.modes=OrderedDict()
        self.pairs={name:[] for name in CAMERAS}
        self.writers={}; self.rows=[]
        retained=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for name in CAMERAS:
            topic='/'+name+'_camera'
            self.create_subscription(Image,topic+'/tags/debug_image',lambda m,n=name:self.on_image(n,m),qos_profile_sensor_data)
            self.create_subscription(CameraInfo,topic+'/vision/camera_info',lambda m,n=name:self.info.update({n:m}),qos_profile_sensor_data)
            self.create_subscription(TagDetectionArray,topic+'/tags/detections',lambda m,n=name:self.on_tags(n,m),10)
        self.create_subscription(TargetEstimate,'/target/status',self.on_target,retained)
        self.create_subscription(MastStatus,'/mast/status',lambda m:setattr(self,'mast',m),retained)
        self.create_subscription(AimStatus,'/aim/status',self.on_aim,retained)
        self.create_subscription(String,'/tracking/status',self.on_mode,retained)
        self.create_subscription(JointState,'/joint_states',self.on_joints,10)
        self.create_subscription(TFMessage,'/sim/ground_truth',self.on_truth,10)

    @property
    def now(self):
        return self.get_clock().now().nanoseconds/1e9

    def on_image(self,name,msg):
        if msg.header.frame_id!=FRAMES[name] or msg.encoding!='bgr8':
            raise RuntimeError('Unexpected '+name+' image frame or encoding')
        at=stamp(msg)
        if self.phase:
            self.pairs[name].append(at)
            put(self.images[name],at,(self.phase,msg),capacity=15)

    def on_tags(self,name,msg):
        if msg.header.frame_id!=FRAMES[name]: raise RuntimeError('Unexpected detection source')
        matches=[d for d in msg.detections if d.id==self.tag_id]
        put(self.tags[name],stamp(msg),matches[0] if len(matches)==1 else None)

    def on_target(self,msg):
        self.target=msg
        if msg.valid and msg.header.frame_id=='base_link':
            p=msg.pose.position
            put(self.estimates,stamp(msg),np.array([p.x,p.y,p.z]))

    def on_joints(self,msg):
        put(self.joints,stamp(msg),{k:float(v) for k,v in zip(msg.name,msg.position)
                                   if k in ('pan_joint','tilt_joint','lift_joint')},capacity=250)

    def on_truth(self,msg):
        for t in msg.transforms:
            if t.child_frame_id=='lighting_robot':
                put(self.truth,stamp(t),transform_matrix(t.transform))

    def on_aim(self,msg):
        self.aim=msg
        put(self.states,stamp(msg),bool(msg.valid))

    def on_mode(self,msg):
        put(self.modes,self.get_clock().now().nanoseconds,json.loads(msg.data)['mode'])

    def head_verification(self,r,at,tag):
        if tag is None: return
        p=tag.pose.position
        p=np.array([p.x,p.y,p.z])
        k=self.info['head'].k
        transform=self.tf.lookup_transform(FRAMES['head'],'light_frame',Time(nanoseconds=at))
        lamp=transform_matrix(transform.transform)
        origin,direction=lamp[:3,3],lamp[:3,0]
        distance=(p[2]-origin[2])/direction[2]
        if distance<=0 or p[2]<=0: return
        spot=pixel(k,origin+distance*direction)
        center=pixel(k,p)
        r.update(head_axis_px=list(spot),head_center_px=list(center),
                 head_error_px=float(np.linalg.norm(np.subtract(center,spot))))

    def world_base_at(self,at):
        lo=next((t for t in reversed(self.truth) if t<=at),None)
        hi=next((t for t in self.truth if t>=at),None)
        if lo is None or hi is None or hi-lo>90_000_000: return None
        start=self.truth[lo]
        if hi==lo: return start
        # Interpolate both translation and rotation at the exposure timestamp.
        end=self.truth[hi]; u=(at-lo)/(hi-lo)
        interp=np.eye(4)
        rotations=Rotation.from_matrix([start[:3,:3],end[:3,:3]])
        interp[:3,:3]=Slerp([0.,1.],rotations)(u).as_matrix()
        interp[:3,3]=(1-u)*start[:3,3]+u*end[:3,3]
        return interp

    def sample(self,at):
        phase=self.images['base'][at][0]
        r=dict(stamp_ns=at,sim_s=at/1e9,phase=phase)
        for name in CAMERAS:
            tag=self.tags[name][at]
            r[name+'_visible']=tag is not None
            if tag is not None:
                p=tag.pose.position
                r[name+'_center_px']=list(pixel(self.info[name].k,(p.x,p.y,p.z)))
        js_at=min(self.joints,key=lambda t:abs(t-at))
        if abs(js_at-at)<=50_000_000: r.update(self.joints[js_at])
        for series,key in [(self.states,'aim_valid'),(self.modes,'compensation_mode')]:
            index=next((t for t in reversed(series) if t<=at),None)
            if index is not None and at-index<200_000_000: r[key]=series[index]
        try:
            self.head_verification(r,at,self.tags['head'][at])
            world_base=self.world_base_at(at)
            if world_base is None: return r
            light=self.tf.lookup_transform('base_link','light_frame',Time(nanoseconds=at))
            world_light=world_base@transform_matrix(light.transform)
            angle,error=independent_ray(world_light,self.world_target)
            r.update(beam_deg=angle,spot_error_m=error,x=float(world_base[0,3]),y=float(world_base[1,3]),
                     yaw=float(np.arctan2(world_base[1,0],world_base[0,0])))
            if at in self.estimates:
                estimate=self.estimates[at]
                r['target_range_m']=float(np.linalg.norm(estimate))
                r['base_pose_error_m']=float(np.linalg.norm(world_base[:3,:3]@estimate+world_base[:3,3]-self.world_target))
        except TransformException:
            pass  # Missing measurements stay absent, and count against acceptance coverage.
        return r

    def drain(self):
        both=self.images['base'].keys() & self.images['head'].keys()
        for at in sorted(both):
            if at>self.get_clock().now().nanoseconds-180_000_000: break
            if any(at not in self.tags[n] for n in CAMERAS) or len(self.info)!=2 or not self.joints: continue
            if self.rows and at<=self.rows[-1]['stamp_ns']:
                for n in CAMERAS: self.images[n].pop(at)
                continue
            r=self.sample(at)
            for name in CAMERAS:
                _,m=self.images[name].pop(at)
                frame=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3)
                if name not in self.writers:
                    writer=cv2.VideoWriter(str(self.out/(name+'.avi')),cv2.VideoWriter_fourcc(*'MJPG'),10.,(m.width,m.height))
                    if not writer.isOpened(): raise RuntimeError('Cannot record '+name)
                    self.writers[name]=writer
                self.writers[name].write(frame)
            self.rows.append(r)

    def close(self):
        for writer in self.writers.values(): writer.release()
        with (self.out/'samples.jsonl').open('w') as stream:
            for row in self.rows: stream.write(json.dumps(row,allow_nan=False)+'\n')
