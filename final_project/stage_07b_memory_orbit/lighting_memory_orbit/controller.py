"""One stationary-target lap. Camera observations and map predictions use separate topics."""
from collections import deque
import json
import math
import time
import numpy as np
import rclpy
from rclpy.clock import Clock,ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy,QoSProfile
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped,Twist
from std_msgs.msg import Bool,String
from std_srvs.srv import Trigger
from tf2_ros import Buffer,TransformListener,TransformException
from lighting_aim_interfaces.msg import AimStatus,MastStatus
from lighting_navigation_interfaces.msg import ObstacleStatus
from lighting_tracking_interfaces.msg import TargetEstimate
from lighting_tag_perception.geometry import transform_matrix
from .localizer import planar
from .path import Lap,reference_in_base,stable_center,correction


class Coordinator(Node):
    def __init__(self,node_name='memory_orbit'):
        super().__init__(node_name)
        self.radius=self.declare_parameter('radius_m',2.).value
        self.speed=self.declare_parameter('speed_mps',.19).value
        self.direction=self.declare_parameter('direction',1).value
        self.lap=Lap(self.radius,self.speed,self.direction)
        self.tf=Buffer(); self.listener=TransformListener(self.tf,self)
        self.phase='idle'; self.active=False; self.reason='awaiting_request'; self.request_id=0
        self.center=self.initial=self.before=None
        self.delta=None; self.correction_stamps=[]; self.visual_samples=deque(maxlen=5)
        self.last_visual=-1; self.image_heartbeat=-1; self.image_wall=-math.inf; self.pending=None
        self.pose=None; self.pose_stamp=-1; self.pose_wall=-math.inf
        self.nav=self.aim=self.mast=None; self.arrivals={}; self.stopped=True
        self.phase_start=0.; self.start_time=0.; self.start_wall=0.; self.last_now=0
        self.manual=Twist(); self.manual_wall=-math.inf
        self.vision_at_lock=-1; self.saw_absence=False; self.return_after=-1; self.status_at=0.
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.velocity=self.create_publisher(Twist,'/base/selected_cmd_vel',1)
        self.ref=self.create_publisher(TargetEstimate,'/orbit360/reference',qos)
        self.status=self.create_publisher(String,'/orbit360/status',qos)
        self.create_subscription(PoseStamped,'/orbit360/map_pose',self.on_pose,10)
        self.create_subscription(TargetEstimate,'/target/status',self.on_visual,qos)
        for key,kind,topic in [('nav',ObstacleStatus,'/navigation/status'),('aim',AimStatus,'/aim/status'),('mast',MastStatus,'/mast/status')]:
            self.create_subscription(kind,topic,lambda m,k=key:self.feedback(k,m),qos)
        self.create_subscription(Bool,'/control/emergency_stopped',self.on_stop,qos)
        self.create_subscription(Bool,'/teleop/takeover',self.on_takeover,10)
        self.create_subscription(Twist,'/teleop/cmd_vel',self.teleop,1)
        self.create_service(Trigger,'/orbit360/start',self.start)
        self.create_service(Trigger,'/orbit360/stop',self.cancel)
        self.create_timer(.04,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def time_ns(self):
        return self.get_clock().now().nanoseconds

    def feedback(self,key,msg):
        setattr(self,key,msg); self.arrivals[key]=time.monotonic()

    def teleop(self,msg):
        if self.active and (abs(msg.linear.x)>.001 or abs(msg.angular.z)>.001):
            self.abort('keyboard_takeover')
        self.manual=msg; self.manual_wall=time.monotonic()

    def on_takeover(self,msg):
        if msg.data and self.active: self.abort('keyboard_takeover')

    def on_stop(self,msg):
        self.stopped=msg.data
        if self.stopped:
            self.manual=Twist(); self.manual_wall=-math.inf
            if self.active: self.abort('emergency_stop')

    def on_pose(self,msg):
        at=Time.from_msg(msg.header.stamp).nanoseconds
        if msg.header.frame_id!='orbit_map' or at<=self.pose_stamp: return
        pose=planar(msg.pose.position,msg.pose.orientation)
        if not np.all(np.isfinite(pose)): return
        self.pose,self.pose_stamp,self.pose_wall=pose,at,time.monotonic()

    def on_visual(self,msg):
        at=Time.from_msg(msg.header.stamp).nanoseconds
        if msg.header.frame_id!='base_link' or msg.tag_id!=0 or at<=self.image_heartbeat: return
        if not -.05<=(self.time_ns()-at)/1e9<.35: return
        if not msg.valid and msg.reason!='target_not_found': return
        self.image_heartbeat=at; self.image_wall=time.monotonic()
        if not msg.valid:
            self.pending=None; self.visual_samples.clear()
            if self.active and self.lap.progress>math.pi/2: self.saw_absence=True
            return
        p=msg.pose.position; xyz=np.array([p.x,p.y,p.z])
        if not np.all(np.isfinite(xyz)): return
        self.pending=(at,xyz)

    def consume_visual(self,now):
        if self.pending is None: return
        at,xyz=self.pending
        if now-at>350_000_000: self.pending=None; return
        try: tf=self.tf.lookup_transform('orbit_map','base_link',Time(nanoseconds=at))
        except TransformException: return
        tr=transform_matrix(tf.transform)
        point=tr[:3,:3]@xyz+tr[:3,3]
        if at-self.last_visual>240_000_000: self.visual_samples.clear()
        self.last_visual=at; self.visual_samples.append((at,point)); self.pending=None

    def batch(self,now):
        if now-self.last_visual>280_000_000 or len(self.visual_samples)<5: return None
        return stable_center([p for _,p in self.visual_samples])

    def location_ready(self,now):
        return self.pose is not None and -.05<=(now-self.pose_stamp)/1e9<.30 and time.monotonic()-self.pose_wall<.38

    def readiness(self,now,check_aim=True):
        if self.stopped: return 'emergency_stop_or_not_ready'
        if not self.location_ready(now): return 'independent_map_localization_stale'
        if now-self.image_heartbeat>550_000_000 or time.monotonic()-self.image_wall>.65: return 'base_camera_stream_stale'
        needed=['nav','mast']+(['aim'] if check_aim else [])
        for key in needed:
            msg=getattr(self,key)
            if msg is None or time.monotonic()-self.arrivals[key]>.45 or (now-Time.from_msg(msg.header.stamp).nanoseconds)>420_000_000:
                return key+'_feedback_stale'
        if not self.nav.motion_permitted: return 'lidar_or_navigation_stop'
        if self.mast.mode!='auto' or self.mast.emergency_stopped: return 'mast_not_automatic'
        if check_aim and (not self.aim.valid or self.aim.limited or self.mast.state!='auto_tracking'):
            return 'lamp_tracking_unavailable'
        return ''

    def start(self,req,reply):
        now=self.time_ns()
        if self.active: reply.message='lap already active'; return reply
        seed=self.batch(now); reason=self.readiness(now)
        if reason or seed is None:
            reply.message=reason or 'need five fresh base-camera observations'; return reply
        if self.aim.pointing_error_rad>math.radians(2.):
            reply.message='waiting for initial lamp alignment'; return reply
        self.lap=Lap(self.radius,self.speed,self.direction)
        self.center=seed.copy(); self.initial=seed.copy(); self.before=None; self.delta=None
        self.vision_at_lock=self.last_visual; self.correction_stamps=[]; self.saw_absence=False
        self.return_after=-1; self.request_id+=1; self.active=True; self.reason=''
        self.start_time=now/1e9; self.start_wall=time.monotonic()
        self.switch('entry',now); self.manual_wall=-math.inf
        reply.success=True; reply.message=f'stationary target locked, lap {self.request_id}'
        return reply

    def aligned_after_return(self):
        return self.aim.pointing_error_rad<math.radians(1.5)

    def switch(self,phase,now):
        self.phase=phase; self.phase_start=now/1e9
        if phase=='reacquire':
            self.return_after=now; self.visual_samples.clear(); self.pending=None
        self.get_logger().info(f'Lap {self.request_id}: {phase}')

    def abort(self,reason):
        self.active=False; self.center=None; self.reason=reason; self.phase='stopped'
        self.manual_wall=-math.inf; self.velocity.publish(Twist())
        self.report(self.time_ns(),True)

    def cancel(self,req,reply):
        self.abort('cancelled'); reply.success=True; reply.message='stopped; a fresh start request is required'
        return reply

    def reference(self,now,point,source=None):
        m=TargetEstimate(); m.header.frame_id='base_link'; m.tag_id=0; m.pose.orientation.w=1.
        if point is not None and self.location_ready(now):
            m.header.stamp=Time(nanoseconds=self.pose_stamp).to_msg()
            xyz=reference_in_base(point,self.pose)
            m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,xyz)
            m.range_m=float(np.linalg.norm(xyz)); m.bearing_rad=math.atan2(xyz[1],xyz[0])
            m.elevation_rad=math.atan2(xyz[2],math.hypot(*xyz[:2])); m.valid=True
            m.reason=source or ('map_prediction_from_fresh_localization' if self.active else 'visual_map_estimate')
        else:
            m.header.stamp=Time(nanoseconds=now).to_msg(); m.reason='no_current_reference'
        self.ref.publish(m)

    def report(self,now,force=False):
        if not force and time.monotonic()-self.status_at<.085: return
        self.status_at=time.monotonic()
        data=dict(stamp_ns=now,phase=self.phase,active=self.active,reason=self.reason,request_id=self.request_id,
                  progress_rad=self.lap.progress,radius_m=self.radius,initial_map=self.initial,
                  target_map=self.center,before_return_map=self.before,correction_m=self.delta,
                  initial_visual_stamp_ns=self.vision_at_lock,last_visual_stamp_ns=self.last_visual,
                  return_after_ns=self.return_after,correction_stamps_ns=self.correction_stamps,
                  saw_absence=self.saw_absence,pose_map=self.pose)
        self.status.publish(String(data=json.dumps(data,default=lambda v:v.tolist(),allow_nan=False)))

    def tick(self):
        now=self.time_ns()
        if now<self.last_now:
            self.abort('clock_reset'); self.pose=None; self.pose_stamp=-1; self.pending=None
            self.image_heartbeat=self.last_visual=-1; self.visual_samples.clear()
        self.last_now=now; self.consume_visual(now)
        if not self.active:
            live=self.batch(now)
            # Continue to point using fresh sightings after return; manual and estop remain authoritative.
            self.reference(now,live if not self.stopped else None)
            self.velocity.publish(self.manual if not self.stopped and time.monotonic()-self.manual_wall<.24 else Twist())
            self.report(now); return
        try:
            reason=self.readiness(now)
            if reason: raise ValueError(reason)
            t=now/1e9
            if t-self.start_time>160 or time.monotonic()-self.start_wall>240: raise ValueError('lap_deadline')
            cmd=Twist()
            if self.phase in ('entry','align','orbit','face'):
                cmd.linear.x,cmd.angular.z=self.lap.step(self.center,self.pose)
                if self.lap.phase!=self.phase: self.switch(self.lap.phase,now)
            elif self.phase=='reacquire':
                if t-self.phase_start>7.: raise ValueError('no_verified_return_observation')
                pts=self.batch(now)
                if pts is not None and self.saw_absence and self.visual_samples[0][0]>self.return_after:
                    self.before=self.center.copy()
                    self.center=correction(self.center,[p for _,p in self.visual_samples])
                    self.delta=float(np.linalg.norm(self.center-self.before))
                    self.correction_stamps=[at for at,_ in self.visual_samples]
                    self.switch('settle',now)
            elif self.phase=='settle':
                if t-self.phase_start>4: raise ValueError('lamp_did_not_settle_after_correction')
                if t-self.phase_start>1.0 and self.aligned_after_return() and self.batch(now) is not None:
                    self.active=False; self.reason='verified_return_corrected'; self.switch('complete',now)
            self.reference(now,self.center)
            self.velocity.publish(cmd); self.report(now)
        except (ValueError,ArithmeticError) as e:
            self.abort(str(e)); self.reference(now,None)


def main():
    rclpy.init(); n=Coordinator()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally:
        if rclpy.ok(): n.velocity.publish(Twist())
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=='__main__': main()
