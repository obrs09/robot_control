"""Join YOLO boxes, rendered depth and calibration strictly at RGB exposure time."""
from collections import OrderedDict
import json
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from lighting_tag_perception.geometry import transform_matrix
from .config import MAP,OPTICAL
from .depth import depth_metres,locate


def stamp(msg):
    return Time.from_msg(msg.header.stamp).nanoseconds


class Localizer(Node):
    def __init__(self):
        super().__init__('rgbd_person_localizer')
        self.tf=Buffer()
        self.listener=TransformListener(self.tf,self)
        self.pending=OrderedDict()
        self.last=-1
        self.clock_seen=-1
        self.positions=self.create_publisher(PointStamped,'/person/rgbd/position',20)
        self.status=self.create_publisher(String,'/person/rgbd/status',30)
        qos=QoSProfile(depth=15,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(String,'/person/detections',self.boxes,30)
        for typ,topic,key in ((Image,'/base_camera/depth/image_raw','depth'),
                               (CameraInfo,'/base_camera/vision/camera_info','rgb_info'),
                               (CameraInfo,'/base_camera/depth/camera_info','depth_info')):
            self.create_subscription(typ,topic,lambda m,k=key:self.store(stamp(m),k,m),qos)
        self.create_timer(.025,self.drain)

    def boxes(self,m):
        data=json.loads(m.data)
        self.store(data['stamp_ns'],'boxes',data)

    def estimate(self,depth,box,k,map_from_optical):
        return locate(depth,box,k,map_from_optical)

    def store(self,at,key,msg):
        now=self.get_clock().now().nanoseconds
        if now<self.clock_seen:
            self.pending.clear(); self.last=-1
        self.clock_seen=now
        if at<=self.last or at>now+100_000_000: return
        self.pending.setdefault(at,{})[key]=msg
        if len(self.pending)>12: del self.pending[min(self.pending)]
        self.drain()

    def drain(self):
        now=self.get_clock().now().nanoseconds
        if now < self.clock_seen:
            self.pending.clear()
            self.last = -1
        self.clock_seen = now
        for at in sorted(self.pending, reverse=True):
            bundle=self.pending[at]
            record=dict(stamp_ns=at,valid=False)
            try:
                if now-at>500_000_000: raise ValueError('rgbd_inputs_or_tf_stale')
                if len(bundle)!=4: continue
                boxes,depth,rgb,info=(bundle[k] for k in ('boxes','depth','rgb_info','depth_info'))
                if (depth.header.frame_id!=OPTICAL or rgb.header.frame_id!=OPTICAL or boxes['frame']!=OPTICAL
                        or len({(p.width,p.height) for p in (rgb,depth,info)}|{(boxes['width'],boxes['height'])})!=1):
                    raise ValueError('rgbd_registration_mismatch')
                # Fortress may label native camera_info with its housing frame. Its
                # pinhole geometry must still agree with the registered colour image.
                if not np.allclose(info.k,rgb.k,atol=1.1,rtol=.003):
                    raise ValueError('rgbd_intrinsics_mismatch')
                if len(boxes['candidates'])!=1: raise ValueError('no_unique_person')
                tf=self.tf.lookup_transform(MAP,OPTICAL,Time(nanoseconds=at))
                center,details=self.estimate(depth_metres(depth),boxes['candidates'][0]['box'],info.k,transform_matrix(tf.transform))
                msg=PointStamped(); msg.header.frame_id=MAP; msg.header.stamp=depth.header.stamp
                msg.point.x,msg.point.y,msg.point.z=map(float,center)
                self.positions.publish(msg)
                record.update(details,valid=True,point_map=center.tolist(),rgb_depth_dt_ns=stamp(depth)-boxes['stamp_ns'],
                              native_info_frame=info.header.frame_id,depth_frame=depth.header.frame_id)
            except TransformException:
                continue
            except ValueError as e:
                record['reason']=str(e)
            consumed = [older for older in self.pending if older <= at]
            record["superseded_frames"] = len(consumed)-1
            self.status.publish(String(data=json.dumps(record,allow_nan=False)))
            self.last=at
            for older in consumed:
                del self.pending[older]
            return


def main():
    rclpy.init(); n=Localizer()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally:
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=='__main__': main()
