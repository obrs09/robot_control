"""Add bounded motion feedforward to fresh stage-4 proposals, never to feedback.

The original /aim/status continues to report the measured CURRENT pointing
error. This node owns only the proposal /aim/command; mast_manager retains sole
actuator ownership, limits, manual selection, emergency stop and watchdogs.
"""
from copy import deepcopy
import json
import math
from pathlib import Path
import time
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from lighting_aim_interfaces.msg import AimCommand, AimStatus
from lighting_tag_perception.geometry import transform_matrix
from lighting_illumination.target_math import FreshSample
from .prediction import compensate_angles


class TrackingCompensator(Node):
    def __init__(self):
        super().__init__('tracking_compensator')
        defaults = {'prediction_horizon':.16, 'max_lead_rad':.15,
            'motion_timeout':.15, 'reference_timeout':.20, 'target_timeout':.40,
            'transform_timeout':.15, 'min_target_distance':.35}
        for name, value in defaults.items(): self.declare_parameter(name, value)
        self.cfg = {name:self.get_parameter(name).value for name in defaults}
        if (not all(math.isfinite(v) for v in self.cfg.values()) or
            not 0. <= self.cfg['prediction_horizon'] <= .25 or
            not 0. <= self.cfg['max_lead_rad'] <= .2 or
            any(not .02 <= self.cfg[k] <= .5 for k in ('motion_timeout','reference_timeout','transform_timeout')) or
            not .1 <= self.cfg['target_timeout'] <= .5 or self.cfg['min_target_distance'] < .1):
            raise ValueError('Invalid tracking compensation configuration')
        limits = yaml.safe_load((Path(get_package_share_directory('lighting_description'))/'config/robot.yaml').read_text())['joints']
        self.pan_limits = (limits['pan_joint']['lower'],limits['pan_joint']['upper'])
        self.tilt_limits = (limits['tilt_joint']['lower'],limits['tilt_joint']['upper'])
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer,self)
        self.reference = self.status = self.odom = self.joints = None
        self.reference_at = self.status_at = 0.
        self.last_reference = self.last_status = self.last_sent = -1
        self.last_ros = self.get_clock().now().nanoseconds
        self.invalid_sent = False
        self.odom_gate = FreshSample(self.cfg['motion_timeout'])
        self.joint_gate = FreshSample(self.cfg['motion_timeout'])
        self.output = self.create_publisher(AimCommand,'/aim/command',1)
        retained = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.diagnostics = self.create_publisher(String,'/tracking/status',retained)
        self.create_subscription(AimCommand,'/aim/reference',self.receive_reference,1)
        self.create_subscription(AimStatus,'/aim/status',self.receive_status,retained)
        self.create_subscription(Odometry,'/base_controller/odom',self.receive_odom,qos_profile_sensor_data)
        self.create_subscription(JointState,'/joint_states',self.receive_joints,10)
        self.create_timer(.025,self.watchdog,clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.add_on_set_parameters_callback(self.validate_parameters)

    def validate_parameters(self, params):
        return SetParametersResult(successful=not any(p.name in self.cfg for p in params),
                                   reason='tracking_configuration_is_startup_only')

    def clocks(self):
        now,wall = self.get_clock().now().nanoseconds,time.monotonic()
        if now < self.last_ros:
            self.reference = self.status = self.odom = self.joints = None
            self.last_reference = self.last_status = self.last_sent = -1
            self.odom_gate = FreshSample(self.cfg['motion_timeout'])
            self.joint_gate = FreshSample(self.cfg['motion_timeout'])
            self.invalid('clock_reset')
        self.last_ros = now
        return now,wall

    def receive_reference(self,msg):
        now,wall = self.clocks()
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp > now+100000000:
            self.invalid('future_reference_header')
            return
        if stamp <= self.last_reference: return
        self.last_reference = stamp
        self.reference,self.reference_at = msg,wall
        if not msg.valid:
            self.invalid(msg.reason or 'invalid_reference')
        else: self.process()

    def receive_status(self,msg):
        now,wall = self.clocks()
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp > now+100000000:
            self.invalid('future_status_header')
            return
        if stamp <= self.last_status: return
        self.last_status = stamp
        self.status,self.status_at = msg,wall
        self.process()

    def receive_odom(self,msg):
        now,wall = self.clocks()
        if self.odom_gate.accept(Time.from_msg(msg.header.stamp).nanoseconds,now,wall)[0]:
            self.odom = msg

    def receive_joints(self,msg):
        now,wall = self.clocks()
        if self.joint_gate.accept(Time.from_msg(msg.header.stamp).nanoseconds,now,wall)[0]:
            self.joints = msg

    def base_diagnostics(self,mode,reason):
        return {'mode':mode,'reason':reason,
            'reference_stamp_ns':self.last_reference,'target_stamp_ns':None,
            'horizon_sec':self.cfg['prediction_horizon'],
            'lead_pan_rad':0.,'lead_tilt_rad':0.,'lead_limited':False,
            'base_vx_mps':None,'base_vy_mps':None,'base_yaw_rps':None,'lift_velocity_mps':None,
            'odom_age_sec':None,'joint_age_sec':None,'reference_age_sec':None}

    def publish(self,command,diagnostics):
        self.output.publish(command)
        self.diagnostics.publish(String(data=json.dumps(diagnostics,allow_nan=False)))
        self.invalid_sent = not command.valid

    def invalid(self,reason):
        msg = deepcopy(self.reference) if self.reference is not None else AimCommand()
        msg.valid,msg.reason = False,reason
        self.publish(msg,self.base_diagnostics('invalid',reason))

    def reference_reason(self,now,wall):
        msg = self.reference
        if msg is None: return 'missing_reference'
        if not msg.valid: return msg.reason or 'invalid_reference'
        age = (now-Time.from_msg(msg.header.stamp).nanoseconds)/1e9
        target_age = (now-Time.from_msg(msg.target_stamp).nanoseconds)/1e9
        if not -.1 <= age <= self.cfg['reference_timeout'] or wall-self.reference_at > self.cfg['reference_timeout']:
            return 'stale_reference'
        if not -.1 <= target_age <= self.cfg['target_timeout']: return 'stale_target'
        if msg.header.frame_id != 'base_link': return 'invalid_reference_frame'
        if not all(math.isfinite(v) for v in (msg.pan_rad,msg.tilt_rad)): return 'nonfinite_reference'
        if not (self.pan_limits[0] <= msg.pan_rad <= self.pan_limits[1] and
                self.tilt_limits[0] <= msg.tilt_rad <= self.tilt_limits[1]): return 'reference_joint_bounds'
        return ''

    def process(self):
        now,wall = self.clocks()
        reason = self.reference_reason(now,wall)
        if reason:
            self.invalid(reason)
            return
        if self.status is None or self.last_reference != self.last_status or self.last_sent >= self.last_reference:
            return
        self.last_sent = self.last_reference
        if not self.status.valid or self.status.header.frame_id != 'base_link':
            self.invalid(self.status.reason or 'invalid_aim_status')
            return
        msg = deepcopy(self.reference)
        diag = self.base_diagnostics('predictive','velocity_feedforward')
        diag.update(target_stamp_ns=Time.from_msg(msg.target_stamp).nanoseconds,
            reference_age_sec=(now-self.last_reference)/1e9)
        try:
            if msg.limited: raise ValueError('reference_joint_limit')
            if self.odom is None or self.odom_gate.reason(now,wall): raise ValueError('stale_odometry')
            if self.joints is None or self.joint_gate.reason(now,wall): raise ValueError('stale_joint_velocity')
            if self.odom.child_frame_id not in ('base_link','base_footprint'):
                raise ValueError('unexpected_velocity_frame')
            twist = self.odom.twist.twist
            velocities = (twist.linear.x,twist.linear.y,twist.angular.z)
            lift_index = self.joints.name.index('lift_joint')
            if lift_index >= len(self.joints.velocity): raise ValueError('missing_lift_velocity')
            lift_velocity = self.joints.velocity[lift_index]
            if not all(math.isfinite(v) for v in (*velocities,lift_velocity)):
                raise ValueError('nonfinite_velocity')
            diag.update(base_vx_mps=velocities[0],base_vy_mps=velocities[1],base_yaw_rps=velocities[2],
                lift_velocity_mps=lift_velocity,odom_age_sec=(now-self.odom_gate.stamp_ns)/1e9,
                joint_age_sec=(now-self.joint_gate.stamp_ns)/1e9)
            pivot_tf = self.buffer.lookup_transform('base_link','lamp_link',Time())
            tf_age = (now-Time.from_msg(pivot_tf.header.stamp).nanoseconds)/1e9
            if not -.1 <= tf_age <= self.cfg['transform_timeout']: raise ValueError('stale_pivot_transform')
            p = self.status.target_base
            pivot = transform_matrix(pivot_tf.transform)[:3,3]
            solution = compensate_angles([p.x,p.y,p.z],pivot,velocities,lift_velocity,
                self.cfg['prediction_horizon'],self.pan_limits,self.tilt_limits,
                min_distance=self.cfg['min_target_distance'],max_lead_rad=self.cfg['max_lead_rad'])
            pan = msg.pan_rad+solution.lead_pan
            tilt = msg.tilt_rad+solution.lead_tilt
            msg.pan_rad = float(np.clip(pan,*self.pan_limits))
            msg.tilt_rad = float(np.clip(tilt,*self.tilt_limits))
            msg.limited = bool(solution.limited or abs(pan-msg.pan_rad)>1e-8 or abs(tilt-msg.tilt_rad)>1e-8)
            msg.reason = 'predictive_joint_limit' if msg.limited else 'predictive_tracking'
            diag.update(lead_pan_rad=msg.pan_rad-self.reference.pan_rad,
                        lead_tilt_rad=msg.tilt_rad-self.reference.tilt_rad,lead_limited=solution.lead_limited)
        except (ValueError,IndexError,TransformException) as error:
            # A stale velocity is never extrapolated; keep the valid stage-4
            # current-pose proposal until its original source timestamp expires.
            diag.update(mode='fallback',reason=str(error) if isinstance(error,ValueError) else 'missing_motion_transform')
        self.publish(msg,diag)

    def watchdog(self):
        now,wall = self.clocks()
        reason = self.reference_reason(now,wall)
        if not reason and (self.status is None or wall-self.status_at > self.cfg['reference_timeout']):
            reason = 'stale_aim_status'
        if reason and not self.invalid_sent: self.invalid(reason)


def main():
    rclpy.init()
    node = TrackingCompensator()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
