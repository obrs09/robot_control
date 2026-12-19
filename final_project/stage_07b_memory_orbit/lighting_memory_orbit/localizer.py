"""Map localization from wheel odometry and LiDAR, independent of both cameras."""
import math
from pathlib import Path
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped,TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer,TransformBroadcaster,TransformListener,TransformException
from lighting_orbit_control.polar import wrap
from .room import compose,inverse,fit_walls


def planar(position,orientation):
    yaw=math.atan2(2*(orientation.w*orientation.z+orientation.x*orientation.y),
                   1-2*(orientation.y**2+orientation.z**2))
    return np.array([position.x,position.y,yaw])


class RoomLocalizer(Node):
    def __init__(self):
        super().__init__('room_localizer')
        self.room=yaml.safe_load((Path(__file__).resolve().parents[1]/'config/room.yaml').read_text())
        self.offset=np.zeros(3); self.scan=None
        self.accepted=-1; self.received=-math.inf; self.last_odom=-1
        self.tf=Buffer(); self.listener=TransformListener(self.tf,self); self.broadcast=TransformBroadcaster(self)
        self.output=self.create_publisher(PoseStamped,'/orbit360/map_pose',10)
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/base_controller/odom',self.on_odom,qos_profile_sensor_data)

    def on_scan(self,msg):
        if msg.header.frame_id!='lidar_link' or msg.angle_increment<=0: return
        at=Time.from_msg(msg.header.stamp)
        if at.nanoseconds<=self.accepted: return
        rr=np.asarray(msg.ranges)[::3]
        theta=msg.angle_min+np.arange(len(rr))*3*msg.angle_increment
        ok=np.isfinite(rr)&(rr>msg.range_min)&(rr<msg.range_max-.01)
        self.scan=(at,np.column_stack([rr[ok]*np.cos(theta[ok]),rr[ok]*np.sin(theta[ok])]))

    def on_odom(self,m):
        now=self.get_clock().now().nanoseconds; wall=time.monotonic()
        at=Time.from_msg(m.header.stamp).nanoseconds
        if at<self.last_odom:
            self.scan=None; self.accepted=-1; self.received=-math.inf; self.offset=np.zeros(3)
        if at==self.last_odom or not -.05<(now-at)/1e9<.25: return
        self.last_odom=at
        if m.header.frame_id!='odom' or m.child_frame_id!='base_link': return
        if self.scan is not None:
            ts,pts=self.scan
            try:
                t=self.tf.lookup_transform('odom','lidar_link',ts).transform
            except TransformException:
                pass  # TF can arrive after the scan with the same measurement time.
            else:
                self.scan=None
                if -.04<=(now-ts.nanoseconds)/1e9<.3 and len(pts)>=30:
                    pred=planar(t.translation,t.rotation)
                    try:
                        fit,_,_=fit_walls(pts,compose(self.offset,pred),**self.room)
                        measured=compose(fit,inverse(pred)); diff=measured-self.offset
                        diff[2]=wrap(diff[2]); self.offset+=diff*(.60 if self.accepted>=0 else 1.)
                        self.accepted=ts.nanoseconds; self.received=wall
                    except ValueError:
                        pass
        if self.accepted<0 or now-self.accepted>450_000_000 or wall-self.received>.5: return
        pose=compose(self.offset,planar(m.pose.pose.position,m.pose.pose.orientation))
        tr=TransformStamped(); tr.header.stamp=m.header.stamp; tr.header.frame_id='orbit_map'; tr.child_frame_id='odom'
        tr.transform.translation.x,tr.transform.translation.y=map(float,self.offset[:2])
        tr.transform.rotation.z=math.sin(self.offset[2]/2); tr.transform.rotation.w=math.cos(self.offset[2]/2)
        self.broadcast.sendTransform(tr)
        loc=PoseStamped(); loc.header=tr.header
        loc.pose.position.x,loc.pose.position.y=map(float,pose[:2])
        loc.pose.orientation.z=math.sin(pose[2]/2); loc.pose.orientation.w=math.cos(pose[2]/2)
        self.output.publish(loc)


def main():
    rclpy.init()
    n=RoomLocalizer()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally:
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=='__main__': main()
