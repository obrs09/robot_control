"""ROS runner and incremental data recorder for a tag-relative Lab 5 turn."""
import csv
import json
import math
import os
import signal
import tempfile
import time
from collections import Counter, deque
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage
import yaml

from my_package.lab5_math import matrix_from_pose, normalize_angle, xytheta, yaw_from_quaternion
from my_package.lab5_tag_navigation import TAG_IDS, TagNavigation


TAG_BY_FRAME = {str(tag): tag for tag in TAG_IDS}


def stamp_ns(header):
    return header.stamp.sec*10**9 + header.stamp.nanosec


def planar_values(pose):
    if pose is None:
        return [None]*3
    x, y, yaw = xytheta(pose)
    return [x,y,math.degrees(yaw)]


def snapshot(path, data, dump):
    tmp = path.with_suffix(path.suffix+'.tmp')
    tmp.write_text(dump(data), encoding='utf-8')
    os.replace(tmp,path)


class TagTurn(Node):
    def __init__(self):
        super().__init__('lab5_tag_turn')
        params = {k:self.declare_parameter(k,v).value for k,v in {
            'method':'classic','target_tag':1,'turn_distance_m':.40,'after_turn_m':.20,
            'max_approach_m':1.20,'run_timeout_s':120.,'allow_motion':False,
            'output_dir':'~/lab5_runs/tag_turn','calibrations_file':''}.items()}
        method=params['method']
        if method not in ('classic','joint') or params['target_tag'] not in TAG_IDS:
            raise ValueError(f'Choose classic/joint and a target_tag from {TAG_IDS}')
        for key in ('turn_distance_m','after_turn_m','max_approach_m','run_timeout_s'):
            if not math.isfinite(params[key]) or params[key] <= 0:
                raise ValueError(key+' must be finite and positive')
        with Path(params['calibrations_file']).open(encoding='utf-8') as f:
            calibration=yaml.safe_load(f)[method]
        camera=matrix_from_pose(calibration['robot_camera_pose'])
        self.nav=TagNavigation(camera,params['target_tag'],params['turn_distance_m'],
                               params['after_turn_m'],params['max_approach_m'])
        self.enabled=params['allow_motion']
        self.timeout=params['run_timeout_s']
        self.started=time.monotonic()
        self.done=None
        self.previous_state=None
        self.last_clock=None
        self.last_ready=self.last_avoid=-math.inf
        self.ready=False
        self.stationary=False
        self.last_odom_frame=None
        self.last_odom_arrival=-math.inf
        self.last_odom_values=None
        self.final_cmd=[None,None]
        self.pending={}
        self.recent_stamps = {tag: deque(maxlen=128) for tag in TAG_IDS}
        self.decisions = {tag: Counter() for tag in TAG_IDS}
        root=Path(params['output_dir']).expanduser()
        root.mkdir(parents=True,exist_ok=True)
        date=datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
        self.folder=Path(tempfile.mkdtemp(prefix=method+'_'+date+'_',dir=root))
        self.traj_file=(self.folder/'trajectory.csv').open('x',newline='',encoding='utf-8',buffering=1)
        self.obs_file=(self.folder/'tag_observations.csv').open('x',newline='',encoding='utf-8',buffering=1)
        self.traj=csv.writer(self.traj_file); self.obs=csv.writer(self.obs_file)
        self.traj.writerow('elapsed_s ros_ns odom_ns phase state wheel_x_m wheel_y_m wheel_yaw_deg A_x_m A_y_m A_yaw_deg requested_v_m_s requested_w_rad_s last_cmd_vel_v_m_s last_cmd_vel_w_rad_s'.split())
        self.obs.writerow('tag_id capture_ns receive_ns age_s decision tx ty tz qx qy qz qw wheel_x_at_capture_m wheel_y_at_capture_m wheel_yaw_at_capture_deg robot_forward_at_capture_m candidate_A_tag_x_m candidate_A_tag_y_m candidate_A_tag_z_m'.split())
        self.save_json('run.json',dict(parameters=params,calibration=calibration,R_T_C=camera.tolist(),
                    origin='first fresh odometry at start A; x forward, y left, z up at robot reference',
                    tracked_tag_ids=TAG_IDS, tf='camera -> numeric tag ID; translation metres, quaternion xyzw',
                    threshold='forward translation in robot frame; corrected for wheel motion since capture',
                    landmark_policy='first valid observation anchors each fixed tag; a later match corrects planar odometry',
                    max_tag_age_s=self.nav.max_age))
        self.save_map()
        self.active=self.create_publisher(Bool,'/lab5/tag_turn/active',10)
        self.motion=self.create_publisher(Twist,'/lab5/tag_turn/cmd_vel',10)
        self.state_pub=self.create_publisher(String,'/lab5/tag_turn/state',10)
        self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
        self.create_subscription(TFMessage,'/tf',self.on_tf,qos_profile_sensor_data)
        self.create_subscription(Bool,'/obstacle_avoidance/ready',self.on_ready,10)
        self.create_subscription(Twist,'/obstacle_avoidance/cmd_vel',self.on_avoid,10)
        self.create_subscription(Twist,'/cmd_vel',self.on_cmd,10)
        self.create_timer(.05,self.tick)
        self.get_logger().info(f'{method}: target Tag {self.nav.target}, threshold {self.nav.turn_distance:.3f} m, '
                               f'post-turn {self.nav.after_turn:.3f} m, motion={self.enabled}. Saving to {self.folder}')

    def save_json(self, name, data):
        snapshot(self.folder/name,data,lambda x:json.dumps(x,ensure_ascii=False,indent=2,allow_nan=False)+'\n')

    def save_map(self):
        data={'frame':'A','units':'metres','source':'odometry-anchored online landmarks'}
        for tag in TAG_IDS:
            pose=self.nav.maps.get(tag)
            data['O_T_M'+str(tag)]=pose.tolist() if pose is not None else None
            data['tag'+str(tag)]={'status':'observed' if pose is not None else 'unseen',
                                   'first_capture_ns':self.nav.first_stamps.get(tag),
                                   'accepted':self.nav.counts[tag], 'decisions':dict(self.decisions[tag])}
        snapshot(self.folder/'tag_map.yaml',data,lambda x:yaml.safe_dump(x,sort_keys=False))

    def on_ready(self,msg):
        self.ready=msg.data; self.last_ready=time.monotonic()

    def on_avoid(self,_msg):
        self.last_avoid=time.monotonic()

    def on_cmd(self,msg):
        self.final_cmd=[msg.linear.x,msg.angular.z]

    def on_odom(self,msg):
        if self.done:
            return
        stamp=stamp_ns(msg.header); now=self.get_clock().now().nanoseconds
        if stamp<=0 or not -50_000_000<=now-stamp<=500_000_000:
            return
        frame=(msg.header.frame_id,msg.child_frame_id)
        if self.last_odom_frame and frame!=self.last_odom_frame:
            self.finish('ODOM_FRAME_CHANGED'); return
        p=msg.pose.pose; q=p.orientation; twist=msg.twist.twist
        values=[p.position.x,p.position.y,q.x,q.y,q.z,q.w,twist.linear.x,twist.angular.z]
        if not all(math.isfinite(v) for v in values) or sum(v*v for v in values[2:6])<1e-12:
            return
        yaw=yaw_from_quaternion(values[2:6])
        if self.last_odom_values:
            t,x,y,a=self.last_odom_values
            if stamp<=t:
                return
            dt=(stamp-t)*1e-9
            if math.hypot(values[0]-x,values[1]-y)>.25+.5*dt or abs(normalize_angle(yaw-a))>.45+1.2*dt:
                self.finish('ODOM_DISCONTINUITY'); return
        self.last_odom_values=(stamp,values[0],values[1],yaw)
        self.last_odom_frame=frame;self.last_odom_arrival=time.monotonic()
        self.nav.odom.add(*self.last_odom_values)
        self.stationary=abs(twist.linear.x)<.015 and abs(twist.angular.z)<.045

    def on_tf(self,msg):
        if self.done:
            return
        now=self.get_clock().now().nanoseconds
        for item in msg.transforms:
            tag = TAG_BY_FRAME.get(item.child_frame_id.lstrip('/'))
            if tag is None or item.header.frame_id.lstrip('/') != 'camera':
                continue
            stamp = stamp_ns(item.header)
            if stamp in self.recent_stamps[tag]:
                continue
            self.recent_stamps[tag].append(stamp)
            t=item.transform.translation; q=item.transform.rotation
            tf=[t.x,t.y,t.z,q.x,q.y,q.z,q.w]
            record=(tag,stamp,now,tf)
            if stamp<=0 or stamp-now>50_000_000 or now-stamp>self.nav.max_age*1e9:
                self.log_tf(record,'stale_or_future')
            elif not all(math.isfinite(v) for v in tf) or tf[2]<=0 or sum(v*v for v in tf[3:])<1e-12:
                self.log_tf(record,'invalid_tf')
            else:
                self.pending[(stamp,tag)]=record

    def log_tf(self,record,decision,odom=None,forward=None,candidate=None):
        tag,stamp,received,tf=record
        self.decisions[tag][decision]+=1
        xyz=candidate[:3,3] if candidate is not None else [None]*3
        self.obs.writerow([tag,stamp,received,(received-stamp)*1e-9,decision,*tf,*planar_values(odom),forward,*xyz])

    def align_observations(self,now):
        for key in sorted(tuple(self.pending),key=lambda k:(k[0],k[1] not in self.nav.maps,k[1])):
            record=self.pending[key]; tag,stamp,_,tf=record
            odom=self.nav.odom.at(stamp)
            if now-stamp>self.nav.max_age*1e9:
                self.log_tf(record,'expired_waiting_for_odom')
            elif odom is None or now<stamp:
                continue
            else:
                decision,forward,candidate=self.nav.observe(tag,stamp,tf,odom)
                self.log_tf(record,decision,odom,forward,candidate)
                if decision=='initialized':
                    self.save_map()
                    self.get_logger().info(f'Tag {tag} now mapped in A')
            del self.pending[key]

    def publish(self,v,w,active):
        self.active.publish(Bool(data=active))
        cmd=Twist(); cmd.linear.x=v;cmd.angular.z=w
        self.motion.publish(cmd)

    def tick(self):
        if self.done:
            self.publish(0.,0.,False);return
        now=self.get_clock().now().nanoseconds; wall=time.monotonic()
        if self.last_clock is not None and now<self.last_clock:
            self.finish('CLOCK_RESET');return
        self.last_clock=now
        self.align_observations(now)
        samples=self.nav.odom.samples
        stamp,pose=samples[-1] if samples else (None,None)
        v=w=0.;active=False
        if wall-self.started>=self.timeout:
            state='TIMEOUT'
        elif stamp is None or wall-self.last_odom_arrival>.5 or now-stamp>500_000_000:
            self.nav.still_since=None
            state='WAIT_ODOM'
        elif not self.ready or wall-self.last_ready>.55:
            state='WAIT_BUMPER'
        elif not self.enabled:
            state='DRY_RUN'
        elif wall-self.last_avoid<.30 and self.nav.phase!='STOPPING' and not self.nav.approach_limit_reached(pose):
            state='AVOIDANCE';active=True
        else:
            v,w,state=self.nav.step(now,pose,self.stationary,stamp)
            active=state not in ('STOPPING','COMPLETE','APPROACH_LIMIT')
        self.publish(v,w,active)
        projected=self.nav.alignment@pose if pose is not None else None
        self.traj.writerow([round(wall-self.started,4),now,stamp,self.nav.phase,state,*planar_values(pose),
                            *planar_values(projected),v,w,*self.final_cmd])
        self.state_pub.publish(String(data=state))
        if state!=self.previous_state:
            self.get_logger().info(state);self.previous_state=state
        if state in ('TIMEOUT','APPROACH_LIMIT','COMPLETE'):
            self.finish(state)

    def finish(self,reason):
        if self.done:
            return
        if rclpy.ok():
            self.publish(0.,0.,False)
        for rec in self.pending.values():
            self.log_tf(rec,'run_ended_before_alignment')
        self.pending.clear()
        self.save_map()
        samples=self.nav.odom.samples
        final=self.nav.alignment@samples[-1][1] if samples else None
        if samples and self.nav.exit_start is not None:
            self.nav.exit_progress, _ = self.nav.exit_displacement(samples[-1][1])
        unseen = sorted(set(TAG_IDS).difference(self.nav.maps))
        self.save_json('summary.json',dict(status=reason,route_complete=reason=='COMPLETE',
            elapsed_s=time.monotonic()-self.started,last_phase=self.nav.phase,trigger=self.nav.trigger,
            turn_deg=self.nav.turn_finished_deg,after_turn_progress_m=self.nav.exit_progress,
            final_A_x_y_yaw_deg=planar_values(final),map_complete={1, 2}.issubset(self.nav.maps),
            all_three_mapped=not unseen,observed_ids=sorted(self.nav.maps),unseen_ids=unseen))
        self.traj_file.flush();self.obs_file.flush();self.done=time.monotonic()
        self.get_logger().info(f'{reason} | mapped {sorted(self.nav.maps)} | saved {self.folder}')


def main(args=None):
    rclpy.init(args=args,signal_handler_options=SignalHandlerOptions.NO)
    node=None
    interrupted=False
    def request_stop(_signum,_frame):
        nonlocal interrupted
        interrupted=True
    handlers={sig:signal.signal(sig,request_stop) for sig in (signal.SIGINT,signal.SIGTERM)}
    try:
        node=TagTurn()
        while rclpy.ok() and (node.done is None or time.monotonic()-node.done<.35):
            if interrupted and not node.done:
                node.finish('INTERRUPTED')
            rclpy.spin_once(node,timeout_sec=.1)
    except (KeyboardInterrupt,ExternalShutdownException):
        if node: node.finish('INTERRUPTED')
    except Exception:
        if node: node.finish('ERROR')
        raise
    finally:
        if node:
            if not node.done: node.finish('INTERRUPTED')
            node.traj_file.close();node.obs_file.close();node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        for sig,previous in handlers.items(): signal.signal(sig,previous)
