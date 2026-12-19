"""Drive the two gimbals and the guarded base from a moving RGB-D observation."""
import json
import math
import signal
import time
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, Twist
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import String
from lighting_memory_orbit.path import reference_in_base
from lighting_person_detection.course import Course
from lighting_person_rgbd.config import MAP
from lighting_tracking_interfaces.msg import TargetEstimate
from .config import FOLLOW
from .control import PersonTrack,drive


class Follower(Course):
    service_names=('/person/start_follow','/person/stop_follow')
    reference_source='moving_person_rgbd'

    def initial_center(self):
        return None

    def __init__(self):
        super().__init__('rgbd_person_follower')
        self.track=PersonTrack()
        self.received=-math.inf
        self.enabled=True
        self.last_clock=-1
        self.spacing=float(self.declare_parameter('distance_m',FOLLOW['distance_m']).value)
        if not math.isfinite(self.spacing) or self.spacing<=0: raise ValueError('distance_m must be positive')
        self.create_subscription(PointStamped,'/person/rgbd/position',self.measure,20)

    def measure(self,msg):
        at=Time.from_msg(msg.header.stamp).nanoseconds
        now=self.get_clock().now().nanoseconds
        if msg.header.frame_id!=MAP or not -.05<=(now-at)/1e9<FOLLOW['stale_s']: return
        if self.track.observe(at,[msg.point.x,msg.point.y,msg.point.z]):
            self.received=time.monotonic()

    def stop(self,request,response):
        self.enabled=False
        self.velocity.publish(Twist())
        response.success,response.message=True,'following paused'
        return response

    def start(self,request,response):
        self.enabled=True
        response.success,response.message=True,'following enabled'
        return response

    def tick(self):
        now=self.get_clock().now().nanoseconds
        if now<self.last_clock:
            self.track=PersonTrack()
        self.last_clock=now
        target=self.track.at(self.stamp) if self.pose is not None else None
        fresh=(self.track.at(now) is not None and time.monotonic()-self.received<.80)
        valid=bool(fresh and target is not None and self.ready(now))
        ref=TargetEstimate()
        ref.header.frame_id='base_link'
        ref.header.stamp=Time(nanoseconds=max(0,self.stamp)).to_msg()
        ref.tag_id=0
        ref.pose.orientation.w=1.
        ref.valid=valid
        ref.reason=self.reference_source if valid else 'awaiting_fresh_measurements'
        command=Twist()
        if valid:
            relative=reference_in_base(target,self.pose)
            ref.pose.position.x,ref.pose.position.y,ref.pose.position.z=map(float,relative)
            c,s=math.cos(self.pose[2]),math.sin(self.pose[2])
            local_velocity=np.array([[c,s],[-s,c]])@self.track.velocity
            if self.enabled:
                command.linear.x,command.angular.z=drive(relative,local_velocity,self.spacing)
        self.phase='paused' if not self.enabled else ('following' if valid else 'waiting')
        self.reason='' if valid else ref.reason
        self.ref.publish(ref)
        self.velocity.publish(command)
        self.status.publish(String(data=json.dumps(dict(stamp_ns=now,phase=self.phase,reason=self.reason,
            ready=valid,source=self.reference_source,observation_ns=self.track.stamp,
            target_map=target.tolist() if valid else None,orbit_center=None,distance_m=self.spacing,
            person_velocity_map=self.track.velocity.tolist(),linear_mps=command.linear.x,angular_rps=command.angular.z))))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=Follower()
    stopping=False
    def stop(*_):
        nonlocal stopping
        stopping=True
    for sig in (signal.SIGINT,signal.SIGTERM): signal.signal(sig,stop)
    try:
        while rclpy.ok() and not stopping: rclpy.spin_once(node,timeout_sec=.1)
    finally:
        if rclpy.ok(): node.velocity.publish(Twist())
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=='__main__': main()
