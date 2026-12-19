"""Both pointing controllers and the stationary-person lap use only measured positions."""
from collections import deque
import math
import signal
import time
import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, Twist
from rclpy.time import Time
from rclpy.signals import SignalHandlerOptions
from lighting_person_detection.course import Course
from .config import CFG,MAP


class MeasuredCourse(Course):
    reference_source='yolo_rgbd'

    def initial_center(self):
        return None

    def __init__(self):
        self.samples=deque(maxlen=7)
        self.last_measurement=-1
        self.received=-math.inf
        self.lock_stamps=[]
        super().__init__('measured_person_course')
        self.create_subscription(PointStamped,'/person/rgbd/position',self.measure,25)

    def on_pose(self,msg):
        stamp=Time.from_msg(msg.header.stamp).nanoseconds
        if self.stamp>=0 and stamp<self.stamp-500_000_000:
            self.samples.clear(); self.center=None; self.last_measurement=-1
            if self.phase in ('entry','align','orbit','face'): self.phase,self.reason='stopped','clock_reset'
        super().on_pose(msg)

    def measure(self,msg):
        stamp=Time.from_msg(msg.header.stamp).nanoseconds
        now=self.get_clock().now().nanoseconds
        xyz=np.array([msg.point.x,msg.point.y,msg.point.z])
        if (msg.header.frame_id!=MAP or not np.isfinite(xyz).all() or stamp<=self.last_measurement
                or not -.04<=(now-stamp)/1e9<CFG['orbit_measurement_timeout_s']): return
        if stamp-self.last_measurement>500_000_000:
            self.samples.clear(); self.center=None
        if self.samples and np.linalg.norm(xyz-np.median([p for _,p in self.samples],axis=0))>.40: return
        self.samples.append((stamp,xyz))
        self.last_measurement=stamp; self.received=time.monotonic()
        if len(self.samples)>=3:
            latest=np.median([p for _,p in list(self.samples)[-3:]],axis=0)
            self.center=latest if self.center is None else .65*latest+.35*self.center

    def ready(self,now):
        return (self.center is not None and -.04<=(now-self.last_measurement)/1e9<CFG['orbit_measurement_timeout_s']
            and time.monotonic()-self.received<.8 and super().ready(now))

    def start(self,req,reply):
        if self.phase in ('idle','stopped','complete'):
            if len(self.samples)<5 or self.samples[-1][0]-self.samples[0][0]>900_000_000:
                reply.message='waiting_for_fresh_rgbd_observations'; return reply
            points=[p for _,p in self.samples]
            seed=np.median(points,axis=0)
            if np.max(np.linalg.norm(points-seed,axis=1))>.12:
                reply.message='person_position_not_stable'; return reply
        reply=super().start(req,reply)
        if reply.success:
            self.orbit_center=seed
            self.lock_stamps=[s for s,_ in self.samples]
        return reply

    def tick(self):
        if self.phase in ('entry','align','orbit','face'):
            now=self.get_clock().now().nanoseconds
            if (self.center is None or (now-self.last_measurement)/1e9>=CFG['orbit_measurement_timeout_s']
                    or time.monotonic()-self.received>=.8):
                self.phase,self.reason='stopped','person_measurement_stale'
            elif np.linalg.norm(self.center[:2]-self.orbit_center[:2])>.32:
                self.phase,self.reason='stopped','person_left_locked_orbit'
        super().tick()

    def target_status(self):
        return dict(source=self.reference_source, observation_ns=self.last_measurement,
                    target_map=None if self.center is None else self.center.tolist(),
                    orbit_center=None if self.orbit_center is None else self.orbit_center.tolist(),
                    lock_stamps=self.lock_stamps)


def main():
    # Finish the current controller callback before destroying the ROS context.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO); n=MeasuredCourse()
    stopping=False
    def stop_signal(*_):
        nonlocal stopping
        stopping=True
    for sig in (signal.SIGINT,signal.SIGTERM): signal.signal(sig,stop_signal)
    try:
        while rclpy.ok() and not stopping: rclpy.spin_once(n,timeout_sec=.1)
    finally:
        if rclpy.ok(): n.velocity.publish(Twist())
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=='__main__': main()
