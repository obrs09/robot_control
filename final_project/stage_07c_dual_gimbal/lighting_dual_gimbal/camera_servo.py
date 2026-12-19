"""Position the chassis imager from its own pivot, encoders and measured base velocity."""
import math
from pathlib import Path
import time

import numpy as np
import rclpy
import yaml
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from lighting_aim_control.kinematics import look_at
from lighting_aim_interfaces.msg import AimStatus, MastStatus
from lighting_tracking_interfaces.msg import TargetEstimate
from lighting_tracking_optimization.prediction import predict_target
from .trajectory import CameraTrajectory

JOINTS = ['camera_pan_joint', 'camera_tilt_joint']
HORIZON = .065


def stamp(msg):
    return Time.from_msg(msg.header.stamp).nanoseconds


class CameraServo(Node):
    def __init__(self):
        super().__init__('camera_gimbal_servo')
        cfg = yaml.safe_load((Path(__file__).resolve().parents[1]/'config/camera_gimbal.yaml').read_text())
        self.pivot = np.array(cfg['mount'])
        self.bounds = [(cfg[j]['lower'], cfg[j]['upper']) for j in JOINTS]
        self.plan = CameraTrajectory([cfg[j]['speed'] for j in JOINTS], self.bounds, HORIZON)
        self.reference = self.joints = self.odom = None
        self.arrived = {}
        self.enabled = False
        self.stopped = True
        self.holding = False
        self.last_clock = -1
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.trajectory = self.create_publisher(JointTrajectory, '/camera_gimbal_controller/joint_trajectory', 1)
        self.status = self.create_publisher(AimStatus, '/camera_gimbal/status', retained)
        self.create_subscription(TargetEstimate, '/orbit360/reference', lambda m: self.remember('reference', m), retained)
        self.create_subscription(JointState, '/joint_states', lambda m: self.remember('joints', m), 10)
        self.create_subscription(Odometry, '/base_controller/odom', lambda m: self.remember('odom', m), qos_profile_sensor_data)
        self.create_subscription(Bool, '/control/emergency_stopped', lambda m: setattr(self, 'stopped', m.data), retained)
        self.create_subscription(MastStatus, '/mast/status', self.mast_mode, retained)
        self.create_timer(.03, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def remember(self, key, msg):
        setattr(self, key, msg)
        self.arrived[key] = time.monotonic()

    def mast_mode(self, msg):
        self.enabled = msg.mode == 'auto' and not msg.emergency_stopped
        self.arrived['mast'] = time.monotonic()

    def fresh(self, key, now, timeout):
        msg = getattr(self, key)
        return (msg is not None and -.05 <= (now-stamp(msg))/1e9 <= timeout
                and time.monotonic()-self.arrived[key] <= timeout)

    def drive(self, measured, goal):
        end = JointTrajectoryPoint(positions=list(map(float, goal)),
                                   time_from_start=Duration(nanosec=round(HORIZON*1e9)))
        start = JointTrajectoryPoint(positions=list(map(float, measured)))
        self.trajectory.publish(JointTrajectory(joint_names=JOINTS, points=[start, end]))

    def tick(self):
        when = self.get_clock().now()
        now = when.nanoseconds
        if now < self.last_clock:
            self.joints = self.odom = self.reference = None
            self.arrived.clear()
            self.holding = False
            self.plan.previous = None
        self.last_clock = now
        status = AimStatus()
        status.header.stamp, status.header.frame_id = when.to_msg(), 'base_link'
        status.mode = 'auto' if self.enabled else 'manual'
        current = None
        try:
            if not self.fresh('joints', now, .3):
                raise ValueError('waiting_for_camera_encoders')
            measured = dict(zip(self.joints.name, self.joints.position))
            current = np.array([measured[j] for j in JOINTS])
            if not np.all(np.isfinite(current)):
                current = None
                raise ValueError('invalid_encoders')
            if self.stopped or not self.enabled or time.monotonic()-self.arrived.get('mast', 0.) > .45:
                raise ValueError('camera_motion_disabled')
            if not self.fresh('reference', now, .30) or not self.reference.valid:
                raise ValueError('no_fresh_shared_target')
            if self.reference.header.frame_id != 'base_link' or self.reference.tag_id != 0:
                raise ValueError('unexpected_target')
            if not self.fresh('odom', now, .22) or self.odom.child_frame_id != 'base_link':
                raise ValueError('missing_body_velocity')
            p = self.reference.pose.position
            twist = self.odom.twist.twist
            velocity = [twist.linear.x, twist.linear.y, twist.angular.z]
            age = max(0., (now-stamp(self.reference))/1e9)
            if age > .25:
                raise ValueError('shared_target_too_old_for_prediction')
            target = predict_target([p.x, p.y, p.z], velocity, age)
            # The camera sits on the chassis. Only chassis motion advances its pivot.
            future = predict_target(target, velocity, .105)
            goal = look_at(future, self.pivot, *self.bounds)
            if goal.limited:
                status.limited = True
                raise ValueError('camera_joint_limit')
            pan, tilt = current
            axis = np.array([math.cos(pan)*math.cos(tilt), math.sin(pan)*math.cos(tilt), math.sin(tilt)])
            delta = target-self.pivot
            status.pointing_error_rad = math.atan2(np.linalg.norm(np.cross(axis, delta)), np.dot(axis, delta))
            status.target_base = Point(x=float(target[0]), y=float(target[1]), z=float(target[2]))
            status.desired_pan_rad, status.desired_tilt_rad = goal.pan, goal.tilt
            status.target_age_sec = age
            self.drive(*self.plan.segment(now/1e9, current, [goal.pan, goal.tilt]))
            status.valid, status.reason, self.holding = True, self.reference.reason, False
        except (ValueError, KeyError) as error:
            status.reason = str(error)
            self.plan.previous = None
            if current is not None and not self.holding:
                self.drive(current, current)
                self.holding = True
        self.status.publish(status)


def main():
    rclpy.init()
    node = CameraServo()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
