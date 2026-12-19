"""Independent scoring from Gazebo body poses, camera encoders and the physical lamp frame."""
from bisect import bisect_right
import json
import sys
from pathlib import Path
import cv2
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from lighting_aim_interfaces.msg import AimStatus
from lighting_tag_perception.geometry import transform_matrix
from lighting_person_rgbd.config import CFG,STAGE
from lighting_person_rgbd.depth import depth_metres

sys.path.insert(0,str(STAGE.parent/'stage_08a_person_detection/tests'))
from observer import Observer,Series,stamp


def angular_error(axis,delta):
    return float(np.degrees(np.arctan2(np.linalg.norm(np.cross(axis,delta)),np.dot(axis,delta))))


def project(point,optical,k):
    v=(point-optical[:3,3])@optical[:3,:3]
    return [float(k[0]*v[0]/v[2]+k[2]),float(k[4]*v[1]/v[2]+k[5])]


class RGBDObserver(Observer):
    def __init__(self,out):
        super().__init__(out)
        self.rgbd={}; self.states={}; self.depth_frames={}; self.depth_writer=None
        self.lamp=None; self.tfs={}; self.fixed={}
        retained=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String,'/person/rgbd/status',self.on_rgbd,50)
        self.create_subscription(AimStatus,'/aim/status',lambda m:setattr(self,'lamp',m),retained)
        self.create_subscription(TFMessage,'/tf',lambda m:self.transforms(m,False),100)
        self.create_subscription(TFMessage,'/tf_static',lambda m:self.transforms(m,True),
                                 QoSProfile(depth=24,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Image,'/base_camera/depth/image_raw',self.depth,
                                 QoSProfile(depth=20,reliability=ReliabilityPolicy.BEST_EFFORT))

    def on_rgbd(self,m):
        obs=json.loads(m.data)
        self.rgbd[obs['stamp_ns']]=obs

    def transforms(self,msg,fixed):
        wanted={'odom','base_link','mast_link','lift_link','pan_link','lamp_link','light_frame',
                'base_camera_pivot','base_camera_yaw_link','base_camera_link','base_camera_optical_frame'}
        for tr in msg.transforms:
            if tr.child_frame_id not in wanted: continue
            key=(tr.header.frame_id,tr.child_frame_id)
            if fixed: self.fixed[key]=transform_matrix(tr.transform)
            else: self.tfs.setdefault(key,{})[stamp(tr)]=transform_matrix(tr.transform)

    def course(self,msg):
        super().course(msg)
        self.states[self.status['stamp_ns']]=self.status

    def depth(self,msg):
        if not self.record: return
        t=stamp(msg)
        if t in self.depth_frames: return
        d=depth_metres(msg)[::2,::2]
        good=np.isfinite(d)&(d>.15)&(d<6.)
        gray=np.zeros(d.shape,np.uint8)
        gray[good]=np.clip((6.-d[good])/5.85*255,0,255).astype(np.uint8)
        picture=cv2.applyColorMap(gray,cv2.COLORMAP_TURBO); picture[~good]=[25,32,34]
        if self.depth_writer is None:
            self.depth_writer=cv2.VideoWriter(str(self.out/'depth.avi'),cv2.VideoWriter_fourcc(*'MJPG'),10.,
                                             (picture.shape[1],picture.shape[0]))
            if not self.depth_writer.isOpened(): raise RuntimeError('Cannot record depth')
        self.depth_frames[t]=len(self.depth_frames)
        self.depth_writer.write(picture)

    def close(self):
        if self.depth_writer is not None: self.depth_writer.release()
        super().close()

    def measured_rows(self,ranges,xy):
        groups=super().measurements(ranges,expected_xy=xy)
        dynamic={k:Series(v) for k,v in self.tfs.items()}
        def chain(at,frames):
            tf=np.eye(4)
            for k in zip(frames,frames[1:]):
                tf=tf@(self.fixed[k] if k in self.fixed else dynamic[k].at(at,pose=True))
            return tf
        base,person,body=map(Series,(self.base,self.person,self.body))
        hull=self.subject_hull()
        height_low,height_high=hull[:,2].min(),hull[:,2].max()
        truth_z=height_low+CFG['height_fraction']*(height_high-height_low)
        self.reference_height=float(truth_z)
        # The surveyed room and Gazebo have identical floor-plan axes and origin.
        # The 7B planar odometry uses the base_link height as its vertical datum.
        geometry=Path(get_package_share_directory('lighting_description'))/'config/robot.yaml'
        map_origin=np.array([0.,0.,yaml.safe_load(geometry.read_text())['base_height']])
        state_times=sorted(self.states)
        for rows in groups.values():
            for r in rows:
                t=r['stamp_ns']; b=base.at(t,pose=True)
                actor=person.at(t,pose=True)@body.at(t,pose=True)
                truth=actor[:3,3]+actor[:3,2]*truth_z
                optical=b@chain(t,('base_link','base_camera_pivot','base_camera_yaw_link','base_camera_link','base_camera_optical_frame'))
                lamp=b@chain(t,('base_link','mast_link','lift_link','pan_link','lamp_link','light_frame'))
                map_from_base=chain(t,('orbit_map','odom','base_link'))
                world_from_map=b@np.linalg.inv(map_from_base)
                if t not in self.rgbd: raise ValueError(f'No estimator result for exposure {t}')
                obs=self.rgbd[t]
                state_index=bisect_right(state_times,t)-1
                if state_index<0: raise ValueError(f'No controller sample before {t}')
                state=self.states[state_times[state_index]]
                if t-state['stamp_ns']>250_000_000 or t not in self.depth_frames:
                    raise ValueError(f'Unpaired control or depth at {t}')
                r.update(valid=obs['valid'],rgbd_reason=obs.get('reason','measured'),truth_xyz=truth.tolist(),
                    truth_uv=project(truth,optical,self.info.k),depth_index=self.depth_frames[t],
                    lamp_deg=angular_error(lamp[:3,0],truth-lamp[:3,3]),
                    camera_deg=angular_error(optical[:3,2],truth-optical[:3,3]),
                    lamp_origin=lamp[:3,3].tolist(),lamp_axis=lamp[:3,0].tolist(),
                    camera_origin=optical[:3,3].tolist(),camera_axis=optical[:3,2].tolist(),
                    control_valid=state['ready'], last_control_image_ns=state['observation_ns'],
                    control_source=state['source'],orbit_center=state['orbit_center'])
                if obs['valid']:
                    raw=np.array(obs['point_map'])+map_origin
                    delta=raw-truth
                    visual=world_from_map[:3,:3]@obs['point_map']+world_from_map[:3,3]
                    r.update(measured_xyz=raw.tolist(),observed_xyz_map=obs['point_map'],
                        estimated_uv=project(visual,optical,self.info.k),depth_m=obs['depth_m'],
                        rgb_depth_dt_ns=obs['rgb_depth_dt_ns'],pixel=obs['pixel'],foreground_samples=obs['foreground_samples'],
                        position_cm=float(100*np.linalg.norm(delta)),horizontal_cm=float(100*np.linalg.norm(delta[:2])),
                        height_error_cm=float(100*delta[2]),observed_height_m=obs['standing_height_m'])
                if state['target_map'] is not None:
                    filtered=np.array(state['target_map'])+map_origin
                    r['control_position_cm']=float(100*np.linalg.norm(filtered-truth))
                if state['orbit_center'] is not None:
                    center=np.array(state['orbit_center'])+map_origin
                    r['orbit_center_error_cm']=float(100*np.linalg.norm(center[:2]-truth[:2]))
        return groups
