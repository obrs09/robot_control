"""ROS 2 adapter for the shared Lab 7 competition state machine."""
from collections import deque
from dataclasses import dataclass
import json
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseArray, Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Bool, String, UInt32
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from tf2_msgs.msg import TFMessage

from .course import Course
from .lab5_math import matrix_from_pose, yaw_from_quaternion
from .localization import MapOdom
from .mission import BaseSample, Mission
from .stereo import source_cleared, station_target
from lab6_vacuum.stack import stack_layer


def yaw(q):
    return yaw_from_quaternion([q.x,q.y,q.z,q.w])


@dataclass
class ArmGoal:
    handle: object = None
    outcome: str = None
    canceled: bool = False


class RaceNode(Node):
    def __init__(self):
        super().__init__('competition')
        course_path=self.declare_parameter('course','').value
        self.course=Course(course_path, base_only=self.declare_parameter('base_only',False).value)
        self.enabled=self.declare_parameter('enable_motion',False).value
        self.logdir=Path(self.declare_parameter('log_dir','~/lab7_runs').value).expanduser()
        cfg=self.course.mobile
        self.map_odom=MapOdom(self.course)
        self.odom=None
        self.last_odom=None
        self.count=None
        self.count_stamp=None
        self.arm_stopped=set()
        self.fault_latched=False
        self.observations={s:deque(maxlen=12) for s in self.course.order}
        self.pick_clients={}
        self.stage_clients={}
        self.stage_enabled={}
        self.jobs={}
        self.docked={}
        self.stream=None
        self.last_event=0
        self.last_avoid=None
        self.last_avoid_cmd=None
        self.last_straight_state=None
        self.last_output=self.last_wheels=self.last_ir=self.last_hit=None
        self.last_contact=None
        self.request=(0.,0.,False)
        self.next_trace=0.
        self.tag_start={}
        self.waiting_tag=None
        self.tf_parents={}
        self.avoid_ready=False
        self.tf=Buffer()
        self.tf_listener=TransformListener(self.tf,self)
        self.drive_pub=self.create_publisher(Twist,'/lab7/drive',10)
        self.lease=self.create_publisher(Bool,'/lab7/drive_enabled',10)
        self.status=self.create_publisher(String,'/lab7/status',10)
        self.create_subscription(Odometry,cfg['odom_topic'],self.on_odom,qos_profile_sensor_data)
        if cfg['localization']=='odom_tags':
            self.create_subscription(TFMessage,'/tf',self.on_tags,qos_profile_sensor_data)
        self.create_subscription(Bool,'/obstacle_avoidance/ready',self.on_ready,10)
        self.create_subscription(Twist,'/obstacle_avoidance/cmd_vel',self.on_avoid_cmd,10)
        self.create_subscription(Bool,'/lab7/estop',self.estop,10)
        if not self.course.base_only:
            self.create_subscription(UInt32,cfg['receipt_topic'],self.on_receipt,10)
            self.connect_stations()
        self.mission=Mission(self.course,self)
        if self.course.base_only:
            self.create_subscription(Twist,cfg['cmd_vel_topic'],self.on_output,qos_profile_sensor_data)
        if cfg.get('straight_test'):
            from create_msgs.msg import Bumper
            self.pivot_pub=self.create_publisher(Twist,'/lab7/ir_pivot',1)
            self.create_subscription(Bumper,cfg['bumper_topic'],self.on_bumper,qos_profile_sensor_data)
            self.create_subscription(String,'/obstacle_avoidance/straight_state',self.on_straight_state,10)
        self.create_service(Trigger,'/lab7/start',self.start)
        self.create_service(Trigger,'/lab7/stop',self.stop_run)
        self.create_timer(.05,self.tick)

    def connect_stations(self):
        from lab6_pick_place.action import PickPlace
        from xarm_msgs.msg import RobotMsg

        self.pick_goal_type = PickPlace.Goal
        for st in self.course.order:
            ns=f'/lab7/{st}'
            self.pick_clients[st]=ActionClient(self,PickPlace,ns+'/pick_place_cube')
            self.docked[st]=self.create_publisher(Bool,ns+'/docked',10)
            if self.course.stations[st]['stage_at_start']:
                self.stage_clients[st]=ActionClient(self,PickPlace,ns+'/stage_cube')
                self.stage_enabled[st]=self.create_publisher(Bool,ns+'/staging_enabled',10)
            self.create_subscription(PoseArray,ns+'/table_objects',
                                     lambda msg,s=st:self.on_objects(s,msg),10)
            self.create_subscription(RobotMsg,ns+'/ufactory/robot_states',
                                     lambda msg,s=st:self.on_arm(s,msg),qos_profile_sensor_data)

    def on_avoid_cmd(self,msg):
        now=time.monotonic()
        previous=self.last_avoid_cmd
        self.last_avoid_cmd=(now,round(msg.linear.x,3),round(msg.angular.z,3))
        if not self.course.mobile.get('straight_test') and self.mission.phase not in ('IDLE','ABORTED','FINISHED'):
            if previous is None or now-previous[0]>.35 or self.last_avoid_cmd[1:]!=previous[1:]:
                self.mission.record(now,'avoidance_override',v=self.last_avoid_cmd[1],w=self.last_avoid_cmd[2])

    def on_straight_state(self,msg):
        self.last_straight_state=time.monotonic()
        self.mission.obstacle_state=msg.data

    def on_bumper(self,msg):
        sectors=('left','front_left','center_left','center_right','front_right','right')
        flags=[s for s in sectors if getattr(msg,'is_light_'+s)]
        raw=[int(getattr(msg,'light_signal_'+s)) for s in sectors]
        self.last_ir=(time.monotonic(),flags,raw)
        if self.course.mobile.get('straight_test'):
            self.mission.follower.observe_lights(*self.last_ir)
        pressed=[side for side in ('left','right') if getattr(msg,'is_'+side+'_pressed',False)]
        if pressed:
            self.last_contact=(self.last_ir[0],pressed,flags,raw)
        if flags:
            self.last_hit=self.last_ir

    def on_output(self,msg):
        self.last_output=(time.monotonic(),msg.linear.x,msg.angular.z)

    def feedback(self,now):
        def sample(item):
            if item is None:
                return None
            return [round(now-item[0],3),round(item[1],4),round(item[2],4)]
        d=dict(request_v_w_enabled=list(self.request),cmd_age_v_w=sample(self.last_output),
               odom_age_v_w=sample(self.last_wheels),avoid_age_v_w=sample(self.last_avoid_cmd),
               obstacle=self.mission.obstacle_state)
        if self.odom is not None:
            d.update(pose=self.odom.pose.round(4).tolist(),stationary=bool(self.odom.stationary))
            if self.odom.odom_pose is not None:
                d['wheel_pose']=self.odom.odom_pose.round(4).tolist()
        if self.last_ir is not None:
            d.update(ir_flags=self.last_ir[1],ir_raw=self.last_ir[2],ir_age_s=round(now-self.last_ir[0],3))
        if self.last_hit is not None:
            d.update(last_hit=self.last_hit[1],last_hit_age_s=round(now-self.last_hit[0],3))
        if self.last_contact is not None:
            stamp,pressed,flags,raw=self.last_contact
            d.update(contact_side=pressed,contact_age_s=round(now-stamp,3),
                     contact_ir_flags=flags,contact_ir_raw=raw)
        return d

    def annotate(self,event,now):
        name=event['event']
        if (name=='route_step_done' and self.odom is not None and self.odom.stationary
                and self.map_odom.finish_wall_track(event)):
            self.odom.pose=np.asarray(event['pose'],dtype=float)
            self.odom.relative_tag=None
        if name=='route_step_start' and event['command']=='wait_tag':
            tag=str(event['value'])
            self.waiting_tag=tag
            self.tag_start=dict(self.map_odom.tag_frames)
            self.tf_parents.clear()
            self.map_odom.set_checkpoint(tag,int(self.odom.stamp*1e9) if self.odom is not None else 0)
        if name=='route_step_start' and event['command'] not in ('forward_m','wait_tag'):
            self.map_odom.clear_reference()
        if name in ('route_tag_skipped','route_tag_confirmed','route_tag_relative','tag_wait_failed'):
            tag=str(event['tag'])
            frames=self.map_odom.tag_frames.get(tag,0)-self.tag_start.get(tag,0)
            check=dict(self.map_odom.tag_checks.get(tag,{}))
            stamp=check.pop('stamp',None)
            if stamp is not None and self.odom is not None:
                check['age_s']=round(self.odom.stamp-stamp*1e-9,3)
            self.waiting_tag=None
            if name!='route_tag_relative':
                self.map_odom.clear_reference()
            self.map_odom.set_checkpoint(None)
            visible={k:v-self.tag_start.get(k,0) for k,v in self.map_odom.tag_frames.items()
                     if v>self.tag_start.get(k,0)}
            return dict(event,frames_in_wait=frames,last_check=check,visible_tf=visible,
                        tf_parent_mismatch=dict(self.tf_parents),
                        diagnosis=check.get('result','no_match') if frames else 'no_matching_TF_during_wait')
        if name in ('ir_pause','ir_blocked','ir_steer','ir_rejoin','turn_progress','a_corner'):
            return dict(event,**self.feedback(now))
        return event

    def on_ready(self,msg):
        self.avoid_ready=bool(msg.data)
        self.last_avoid=time.monotonic()

    def on_receipt(self,msg):
        if (self.course.mobile['receipt_mode']=='sensor' and self.count is not None and
                msg.data<self.count and self.mission.phase not in ('IDLE','FINISHED','ABORTED')):
            self.mission.abort(time.monotonic(),'Receiving counter reset during attempt')
        self.count=int(msg.data)
        self.count_stamp=time.monotonic()

    def on_tags(self,msg):
        for tf in msg.transforms:
            tag=tf.child_frame_id.lstrip('/')
            if tag not in self.map_odom.tags:
                continue
            if tf.header.frame_id.lstrip('/')!=self.course.mobile['camera_frame'].lstrip('/'):
                if self.waiting_tag:
                    self.tf_parents[tag]=tf.header.frame_id
                continue
            p,q=tf.transform.translation,tf.transform.rotation
            try:
                H=matrix_from_pose([p.x,p.y,p.z,q.x,q.y,q.z,q.w])
            except ValueError:
                continue
            self.map_odom.observe(Time.from_msg(tf.header.stamp).nanoseconds,tag,H)

    def on_arm(self,st,msg):
        if msg.state==4 or msg.err:
            self.arm_stopped.add(st)
            if self.mission.phase not in ('IDLE','FINISHED','ABORTED'):
                self.estop(Bool(data=True))
        else:
            self.arm_stopped.discard(st)

    def estop(self,msg):
        if msg.data:
            self.fault_latched=True
            self.mission.abort(time.monotonic(),'E-stop or station controller fault')

    def start(self,req,res):
        if not self.enabled or self.fault_latched or self.arm_stopped or self.mission.phase!='IDLE':
            res.success=False
            res.message=f'Cannot start: enable_motion={self.enabled}, phase={self.mission.phase}, stopped={self.arm_stopped}'
            return res
        self.logdir.mkdir(exist_ok=True,parents=True)
        self.stream=(self.logdir/f'competition_{time.time_ns()}.jsonl').open('x',encoding='utf-8',buffering=1)
        self.mission.start(time.monotonic())
        res.success,res.message=True,'Competition started'
        return res

    def stop_run(self,req,res):
        self.estop(Bool(data=True))
        res.success,res.message=True,'Attempt ended'
        return res

    def seconds_old(self,stamp):
        return (self.get_clock().now().nanoseconds-Time.from_msg(stamp).nanoseconds)*1.e-9

    def on_odom(self,msg):
        if not -.05<=self.seconds_old(msg.header.stamp)<=.5:
            return
        t=Time.from_msg(msg.header.stamp).nanoseconds*1.e-9
        if self.odom is not None and t<=self.odom.stamp:
            return
        cfg=self.course.mobile
        v=msg.twist.twist
        still=bool(np.hypot(v.linear.x,v.linear.y)<.012 and abs(v.angular.z)<.045)
        if cfg['localization']=='tf':
            try:
                tf=self.tf.lookup_transform(cfg['map_frame'],cfg['base_frame'],Time())
                if not -.05<=self.seconds_old(tf.header.stamp)<=.5:
                    return
                p,q=tf.transform.translation,tf.transform.rotation
                loc=np.array([p.x,p.y,yaw(q)])
            except TransformException:
                return
        else:
            p,q=msg.pose.pose.position,msg.pose.pose.orientation
            loc=self.map_odom.update(Time.from_msg(msg.header.stamp).nanoseconds,p.x,p.y,yaw(q),stationary=still)
        if not np.isfinite(loc).all():
            return
        self.odom=BaseSample(loc,still,
                             t,self.map_odom.tag_stamps_seconds(),
                             np.array([p.x,p.y,yaw(q)]) if cfg.get('straight_test') else None,
                             self.map_odom.relative_tag)
        self.last_odom=time.monotonic()
        self.last_wheels=(self.last_odom,v.linear.x,v.angular.z)

    def on_objects(self,station,msg):
        age=self.seconds_old(msg.header.stamp)
        if msg.header.frame_id!=station+'_base' or not 0<=age<=.8:
            return
        timestamp=Time.from_msg(msg.header.stamp).nanoseconds
        frames=self.observations[station]
        if frames and timestamp<=frames[-1][2]:
            return
        points=[np.array([p.position.x,p.position.y,p.position.z]) for p in msg.poses]
        frames.append((time.monotonic()-age,[p for p in points if np.isfinite(p).all()],timestamp))

    def base(self):
        now=time.monotonic()
        if not self.avoid_ready or self.last_avoid is None or now-self.last_avoid>.65:
            return None
        if self.course.mobile.get('straight_test') and (
                self.last_straight_state is None or now-self.last_straight_state>.65):
            return None
        if self.last_odom is None or now-self.last_odom>.5:
            return None
        return self.odom

    def drive(self,v,w,enabled):
        self.request=(round(float(v),4),round(float(w),4),bool(enabled))
        msg=Twist()
        msg.linear.x,msg.angular.z=float(v),float(w)
        self.drive_pub.publish(msg)
        if self.course.mobile.get('straight_test'):
            pivot=Twist()
            if (enabled and v==0. and self.mission.obstacle_state=='IR'
                    and self.mission.follower.ir_state.startswith('FRONT_') and abs(w)<=.25):
                pivot.angular.z=float(w)
            self.pivot_pub.publish(pivot)
        self.lease.publish(Bool(data=bool(enabled)))

    def source_frames(self, station):
        frames = [(s,pts) for s,pts,_ in self.observations[station]]
        return frames if frames and time.monotonic()-frames[-1][0]<=.8 else []

    def target(self,station,excluded,after):
        return station_target(self.course.stations[station],self.source_frames(station),excluded,after)

    def source_cleared(self,station,source,after):
        return source_cleared(self.course.stations[station], self.source_frames(station),source,after)

    def counter(self):
        return self.count if self.count_stamp is not None and time.monotonic()-self.count_stamp<1.5 else None

    def start_stage(self, station, target, slot):
        dest = stack_layer(self.course.stations[station],slot+1)['release_tcp_m']
        return self.send_transfer(station, target, dest, self.stage_clients[station])

    def start_pick(self, station, target, item=None, next_from_stack=False):
        dest = self.course.stations[station]['chute_tcp_m']
        return self.send_transfer(station, target, dest, self.pick_clients[station], next_from_stack)

    def send_transfer(self, station, target, dest, client, next_from_stack=False):
        if not client.server_is_ready():
            return False
        previous = self.jobs.get(station)
        if previous is not None and previous.outcome is None:
            raise RuntimeError(f'{station}: previous arm goal is still active')
        job = self.jobs[station] = ArmGoal()
        msg = self.pick_goal_type()
        msg.next_from_stack = next_from_stack
        msg.cube_pose.header.frame_id = msg.place_point.header.frame_id = station+'_base'
        msg.cube_pose.pose.orientation.w = 1.
        obj = msg.cube_pose.pose.position
        obj.x,obj.y,obj.z = map(float,target)
        pt = msg.place_point.point
        pt.x,pt.y,pt.z = map(float,dest)
        client.send_goal_async(msg).add_done_callback(lambda future: self.accepted(job, future))
        return True

    def accepted(self, job, future):
        try:
            job.handle = future.result()
            if not job.handle.accepted:
                job.outcome = 'Station rejected the transfer'
                return
            if job.canceled:
                job.handle.cancel_goal_async()
            job.handle.get_result_async().add_done_callback(lambda done: self.ended(job, done))
        except Exception as exc:
            job.outcome = str(exc)

    def ended(self, job, future):
        try:
            reply = future.result()
            ok = reply.status == GoalStatus.STATUS_SUCCEEDED and reply.result.success and not reply.result.dry_run
            if ok:
                job.outcome = 'diverted' if reply.result.diverted_to_chute else 'ok'
            else:
                job.outcome = 'Transfer failed: '+reply.result.message
        except Exception as exc:
            job.outcome = str(exc)

    def result(self, station):
        return self.jobs[station].outcome

    def cancel(self):
        for pub in (*self.docked.values(), *self.stage_enabled.values()):
            pub.publish(Bool(data=False))
        for station, job in self.jobs.items():
            job.canceled = True
            if job.handle is not None and job.handle.accepted and job.outcome is None:
                try:
                    job.handle.cancel_goal_async()
                except Exception as exc:
                    self.get_logger().error(f'{station}: failed to send cancellation: {exc}')

    def tick(self):
        self.mission.tick(time.monotonic())
        for station,pub in self.stage_enabled.items():
            pub.publish(Bool(data=self.mission.staging_lease(station)))
        for station,pub in self.docked.items():
            pub.publish(Bool(data=self.mission.loading_lease(station)))
        for event in self.mission.events[self.last_event:]:
            if self.course.base_only:
                event=self.annotate(event,time.monotonic())
            if event['event']=='ABORTED':
                diag=self.map_odom.diagnostics()
                if self.course.mobile.get('straight_test'):
                    diag.update(self.feedback(time.monotonic()))
                    diag['step']=getattr(self.mission.follower,'active',None)
                if self.waiting_tag is not None:
                    diag['checkpoint']=self.annotate(dict(event='tag_wait_failed',tag=self.waiting_tag),time.monotonic())
                diag['avoid_age_v_w']=None
                if self.last_avoid_cmd is not None:
                    stamp,v,w=self.last_avoid_cmd
                    diag['avoid_age_v_w']=[round(time.monotonic()-stamp,2),v,w]
                diag.update(event='base_diagnostic',reason=self.mission.reason)
                line=json.dumps(diag)
                self.get_logger().info(line)
                self.status.publish(String(data=line))
                if self.stream:
                    self.stream.write(line+'\n')
            line=json.dumps(event)
            self.get_logger().info(line)
            if self.stream:
                self.stream.write(line+'\n')
            self.status.publish(String(data=line))
        self.last_event=len(self.mission.events)
        if self.course.base_only and self.mission.phase=='DRIVE' and time.monotonic()>=self.next_trace:
            now=time.monotonic()
            self.next_trace=now+.2
            trace=dict(self.map_odom.diagnostics(),event='base_trace',t=round(now,3),
                       number=getattr(self.mission.follower,'active',None),**self.feedback(now))
            self.status.publish(String(data=json.dumps(trace)))


def main():
    rclpy.init()
    node=RaceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.drive(0.,0.,False)
            node.cancel()
        if node.stream:
            node.stream.close()
        node.destroy_node()
        rclpy.try_shutdown()
