"""Exclusive stage-4 mast output, manual/auto selection and watchdogs."""
import math
from pathlib import Path
import time
import yaml
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.time import Time
from ament_index_python.packages import get_package_share_directory
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from lighting_aim_interfaces.msg import AimCommand, MastStatus
from lighting_aim_interfaces.srv import MoveMast, MoveLift
from lighting_mast_manager.limits import limited_step

JOINTS = ['lift_joint', 'pan_joint', 'tilt_joint']


class MastManager(Node):
    def __init__(self):
        super().__init__('mast_manager')
        defaults = {'auto_start': False, 'command_timeout': .30, 'feedback_timeout': .5,
                    'target_timeout': .5, 'trajectory_horizon': .12,
                    'pan_speed': .75, 'tilt_speed': .55, 'lift_resume_grace': .6}
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.cfg = {key: self.get_parameter(key).value for key in defaults}
        self.limits = yaml.safe_load((Path(get_package_share_directory('lighting_description'))/'config/robot.yaml').read_text())['joints']
        self.mode = 'auto' if self.cfg['auto_start'] else 'manual'
        self.state, self.message = 'waiting_feedback', 'Waiting for safety state and joint feedback'
        self.stopped = None
        self.joints, self.feedback_at = {}, 0.
        self.command, self.command_at = None, 0.
        self.mode_since = self.get_clock().now().nanoseconds
        self.lift_hold = None
        self.hold_sent = False
        self.last_plan = None
        self.goal = None
        self.lift_goal = None
        self.lift_paused_at = None
        self.lift_remaining = 0.
        self.request_id = 0
        self.request_complete = self.request_success = False
        self.request_message = ''
        self.last_ros_time = self.get_clock().now().nanoseconds
        self.output = self.create_publisher(JointTrajectory, '/mast_controller/joint_trajectory', 1)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(MastStatus, '/mast/status', qos)
        self.create_subscription(JointState, '/joint_states', self.receive_joints, 10)
        self.create_subscription(Bool, '/control/emergency_stopped', self.receive_stop, qos)
        self.create_subscription(AimCommand, '/aim/command', self.receive_command, 1)
        self.create_service(SetBool, '/aim/set_enabled', self.set_enabled)
        self.create_service(MoveMast, '/mast/move_manual', self.move_manual)
        self.create_service(MoveLift, '/mast/move_lift', self.move_lift)
        self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.publish_status()

    def fresh_joints(self):
        return all(joint in self.joints for joint in JOINTS) and time.monotonic()-self.feedback_at < self.cfg['feedback_timeout']

    def receive_joints(self, message):
        values = dict(zip(message.name, message.position))
        if all(joint in values and math.isfinite(values[joint]) for joint in JOINTS):
            self.joints.update(values)
            self.feedback_at = time.monotonic()

    def receive_command(self, command):
        self.command, self.command_at = command, time.monotonic()

    def receive_stop(self, message):
        self.stopped = message.data
        if self.stopped:
            self.mode = 'manual'
            self.command = None
            self.mode_since = self.get_clock().now().nanoseconds
            self.finish_manual(False, 'Interrupted by emergency stop')
            self.finish_lift(False, 'Interrupted by emergency stop')
            self.hold_sent = False
            self.hold()
            self.state, self.message = 'emergency_stop', 'Reset stop, then explicitly enable automatic aim again'
        else:
            # Reset releases the stop, but never re-enables automatic motion.
            self.message = 'Safety ready; automatic aim requires explicit enable after a stop'
        self.publish_status()

    def trajectory(self, positions, duration, stop_at_end, start_positions=None):
        message = JointTrajectory(joint_names=JOINTS)
        point = JointTrajectoryPoint(positions=list(map(float, positions)))
        if stop_at_end:
            point.velocities = [0.] * 3
        total_ns = round(duration*1e9)
        point.time_from_start.sec, point.time_from_start.nanosec = divmod(total_ns, 1000000000)
        message.points = ([JointTrajectoryPoint(positions=list(map(float, start_positions)))]
                          if start_positions is not None else []) + [point]
        self.output.publish(message)

    def stream(self, desired, speeds):
        """Continue the commanded reference instead of restarting at lagging feedback.

        Explicit t=0 and t=horizon points keep replacement trajectories continuous.
        A bounded lead over actual feedback prevents a stalled joint accumulating
        an arbitrarily large commanded offset. Every segment still ends shortly.
        """
        now = self.get_clock().now().nanoseconds/1e9
        current = self.bounded_feedback()
        reference = current
        if self.last_plan is not None:
            start, end, stamp, duration = self.last_plan
            fraction = max(0., min(1., (now-stamp)/duration))
            reference = [a+(b-a)*fraction for a, b in zip(start, end)]
            reference = [max(q-v*.25, min(q+v*.25, r))
                         for q, v, r in zip(current, speeds, reference)]
        reference = [max(self.limits[j]['lower'], min(self.limits[j]['upper'], r))
                     for j, r in zip(JOINTS, reference)]
        horizon = self.cfg['trajectory_horizon']
        positions = limited_step(reference, desired, speeds, horizon)
        self.trajectory(positions, horizon, False, start_positions=reference)
        self.last_plan = (reference, positions, now, horizon)
        self.hold_sent = False

    def bounded_feedback(self):
        return [max(self.limits[j]['lower'], min(self.limits[j]['upper'], self.joints[j])) for j in JOINTS]

    def hold(self):
        self.last_plan = None
        if not self.hold_sent and self.fresh_joints():
            self.trajectory(self.bounded_feedback(), .1, True)
            self.hold_sent = True
        # Both manual and auto use finite short trajectories: feedback or process
        # loss cannot leave a long open-loop manual trajectory running.

    def set_enabled(self, request, response):
        if request.data:
            if self.stopped is None or self.stopped or not self.fresh_joints():
                response.success, response.message = False, 'Safety state or fresh feedback unavailable; reset stop first'
                return response
            if self.goal is not None:
                response.success, response.message = False, 'Wait for the manual move to finish'
                return response
            if self.mode != 'auto':
                self.mode = 'auto'
                self.mode_since = self.get_clock().now().nanoseconds
                self.command = None
                self.lift_hold = self.bounded_feedback()[0]
                self.hold_sent = False
            response.message = 'Automatic pan/tilt enabled; lift accepts height changes while aiming'
        else:
            if self.mode == 'auto':
                self.finish_lift(False, 'Automatic aim disabled')
                self.mode = 'manual'
                self.command = None
                self.hold_sent = False
                self.hold()
            response.message = 'Manual mode; automatic proposals are ignored'
        response.success = True
        self.publish_status()
        return response

    def move_manual(self, request, response):
        if self.mode != 'manual' or self.stopped is None or self.stopped or not self.fresh_joints():
            response.message = 'Manual mode, released stop and fresh feedback are required'
            return response
        if self.goal is not None:
            response.message = 'A manual joint move is already running'
            return response
        selected = [request.set_lift, request.set_pan, request.set_tilt]
        if not any(selected) or not math.isfinite(request.duration_sec) or request.duration_sec <= 0:
            response.message = 'Select a joint and a positive finite duration'
            return response
        values = [request.lift_m, request.pan_rad, request.tilt_rad]
        target = [value if use else self.joints[joint] for joint, value, use in zip(JOINTS, values, selected)]
        for joint, value in zip(JOINTS, target):
            if not math.isfinite(value) or not self.limits[joint]['lower']-.0001 <= value <= self.limits[joint]['upper']+.0001:
                response.message = f'Invalid or out-of-range {joint}'
                return response
        target = [max(self.limits[j]['lower'], min(self.limits[j]['upper'], v)) for j, v in zip(JOINTS, target)]
        duration = max(request.duration_sec, max(1.6*abs(value-self.joints[j])/self.limits[j]['velocity'] for j, value in zip(JOINTS, target)))
        self.request_id += 1
        self.request_complete = self.request_success = False
        self.request_message = 'Executing manual joint request'
        start = self.get_clock().now().nanoseconds/1e9
        self.goal = (target, start+duration, self.bounded_feedback(), start)
        self.hold_sent = False
        self.state, self.message = 'manual_moving', 'Executing manual joint request'
        response.accepted, response.request_id, response.duration_sec = True, self.request_id, duration
        response.message = self.message
        self.publish_status()
        return response

    def finish_manual(self, success, message):
        if self.goal is not None:
            self.goal = None
            self.last_plan = None
            self.request_complete, self.request_success = True, success
            self.request_message = message
            self.message = message

    def auto_command_reason(self, now):
        command = self.command
        if command is None or time.monotonic()-self.command_at > self.cfg['command_timeout']:
            return 'command_timeout'
        if not command.valid:
            return command.reason or 'invalid_target'
        stamp = Time.from_msg(command.header.stamp).nanoseconds
        target_stamp = Time.from_msg(command.target_stamp).nanoseconds
        if stamp < self.mode_since or (now-stamp)/1e9 > self.cfg['command_timeout'] or stamp > now+100000000:
            return 'stale_command'
        if (now-target_stamp)/1e9 > self.cfg['target_timeout'] or target_stamp > now+100000000:
            return 'stale_target'
        if command.header.frame_id != 'base_link':
            return 'invalid_command_frame'
        if not all(math.isfinite(value) and self.limits[joint]['lower'] <= value <= self.limits[joint]['upper']
                   for joint, value in [('pan_joint', command.pan_rad), ('tilt_joint', command.tilt_rad)]):
            return 'invalid_command'
        return None

    def move_lift(self, request, response):
        if self.mode != 'auto' or self.stopped is not False or not self.fresh_joints():
            response.message = 'Automatic aim, released stop and fresh feedback are required'
            return response
        if self.goal is not None or self.lift_goal is not None:
            response.message = 'Another joint request is still running'
            return response
        limit = self.limits['lift_joint']
        if (not math.isfinite(request.lift_m) or not limit['lower'] <= request.lift_m <= limit['upper'] or
                not math.isfinite(request.duration_sec) or request.duration_sec <= 0):
            response.message = 'Lift height must be within limits and duration must be positive and finite'
            return response
        now = self.get_clock().now().nanoseconds
        reason = self.auto_command_reason(now)
        if reason or self.command.limited:
            response.message = 'Cannot change lift without a fresh reachable target: '+(reason or 'joint_limit')
            return response
        initial = self.bounded_feedback()[0]
        duration = max(request.duration_sec, 1.6*abs(request.lift_m-initial)/limit['velocity'])
        start = now/1e9
        self.lift_goal = (request.lift_m, start+duration, initial, start)
        self.lift_paused_at = None
        self.lift_hold = initial
        self.request_id += 1
        self.request_complete = self.request_success = False
        self.request_message = 'Changing lift height while automatically aiming'
        self.message = self.request_message
        response.accepted, response.request_id, response.duration_sec = True, self.request_id, duration
        response.message = self.message
        self.publish_status()
        return response

    def finish_lift(self, success, message):
        if self.lift_goal is not None:
            target = self.lift_goal[0]
            self.lift_goal = None
            self.lift_paused_at = None
            # An interrupted lift must not resume towards the old destination.
            self.lift_hold = target if success else None
            self.request_complete, self.request_success = True, success
            self.request_message = self.message = message

    def pause_or_abort_lift(self, reason, now):
        if self.lift_goal is None:
            return
        # Stop output immediately on stale data. Only a short transport/TF gap
        # can retain the request; an actual negative detection always aborts.
        transient = {'stale_target', 'stale_command', 'command_timeout',
                     'stale_transform', 'waiting_for_transform', 'waiting_for_target_transform',
                     'image_timeout', 'stale_image', 'transform_timeout'}
        if reason not in transient:
            self.finish_lift(False, 'Lift interrupted: '+reason)
        elif self.lift_paused_at is None:
            self.lift_paused_at = time.monotonic()
            self.lift_remaining = max(.1, self.lift_goal[1]-now/1e9)
        elif time.monotonic()-self.lift_paused_at > self.cfg['lift_resume_grace']:
            self.finish_lift(False, 'Lift interrupted by sustained data timeout: '+reason)

    def resume_lift(self, now):
        if self.lift_goal is None or self.lift_paused_at is None:
            return
        if time.monotonic()-self.lift_paused_at > self.cfg['lift_resume_grace']:
            self.finish_lift(False, 'Lift interrupted by sustained data timeout')
            return
        target = self.lift_goal[0]
        initial = self.bounded_feedback()[0]
        duration = max(self.lift_remaining, 1.6*abs(target-initial)/self.limits['lift_joint']['velocity'])
        start = now/1e9
        self.lift_goal = (target, start+duration, initial, start)
        self.lift_hold, self.lift_paused_at, self.last_plan = initial, None, None
        self.request_message = 'Fresh target recovered; smoothly resuming lift with automatic aim'

    def publish_status(self):
        message = MastStatus()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'base_link'
        message.mode, message.state, message.message = self.mode, self.state, self.message
        message.emergency_stopped = self.stopped is not False
        message.safety_ready = self.stopped is not None
        message.manual_busy = self.goal is not None
        message.lift_busy = self.lift_goal is not None
        message.lift_target_m = float(self.lift_goal[0] if self.lift_goal is not None else
                                      self.lift_hold if self.lift_hold is not None else self.joints.get('lift_joint', 0.))
        message.request_id = self.request_id
        message.request_complete, message.request_success = self.request_complete, self.request_success
        message.request_message = self.request_message
        self.status_pub.publish(message)

    def tick(self):
        now = self.get_clock().now().nanoseconds
        if now < self.last_ros_time:
            self.mode, self.command = 'manual', None
            self.finish_manual(False, 'Simulation clock reset')
            self.finish_lift(False, 'Simulation clock reset')
            self.hold_sent = False
            self.hold()
        self.last_ros_time = now
        if self.stopped is None or self.stopped:
            self.state = 'emergency_stop' if self.stopped else 'waiting_safety'
            self.hold()
        elif not self.fresh_joints():
            self.finish_manual(False, 'Joint feedback timed out')
            self.finish_lift(False, 'Joint feedback timed out')
            self.state, self.message = 'feedback_timeout', 'Joint feedback timed out'
            self.hold()
        elif self.mode == 'manual':
            if self.goal is None:
                self.state = 'manual_idle'
            else:
                target, end, initial, start = self.goal
                errors = [abs(self.joints[j]-value) for j, value in zip(JOINTS, target)]
                if now/1e9 >= end and all(error < tolerance for error, tolerance in zip(errors, [.015, .025, .025])):
                    self.finish_manual(True, 'Manual joint request completed')
                    self.state = 'manual_idle'
                elif now/1e9 > end+3:
                    self.finish_manual(False, 'Joint target was not reached')
                    self.hold()
                    self.state = 'manual_idle'
                else:
                    horizon = self.cfg['trajectory_horizon']
                    u = max(0., min(1., (now/1e9+horizon-start)/(end-start)))
                    blend = 3*u*u-2*u*u*u
                    reference = [a+(b-a)*blend for a, b in zip(initial, target)]
                    self.stream(reference, [self.limits[j]['velocity'] for j in JOINTS])
                    self.state = 'manual_moving'
        else:
            command = self.command
            reason = self.auto_command_reason(now)
            if reason:
                self.pause_or_abort_lift(reason, now)
                self.state, self.message = 'auto_hold', reason
                self.hold()
            else:
                self.resume_lift(now)
                if self.lift_goal is not None:
                    target, end, initial, start = self.lift_goal
                    if command.limited:
                        self.finish_lift(False, 'Lift interrupted: pointing joint limit')
                        self.hold_sent = False
                        self.hold()
                    elif now/1e9 >= end and abs(self.joints['lift_joint']-target) < .005:
                        self.finish_lift(True, 'Lift reached its target; automatic aim remains ON')
                    elif now/1e9 > end+3:
                        self.finish_lift(False, 'Lift target was not reached')
                        self.hold_sent = False
                        self.hold()
                    else:
                        u = max(0., min(1., (now/1e9+self.cfg['trajectory_horizon']-start)/(end-start)))
                        self.lift_hold = initial+(target-initial)*(3*u*u-2*u*u*u)
                if self.lift_hold is None:
                    self.lift_hold = self.bounded_feedback()[0]
                desired = [self.lift_hold, command.pan_rad, command.tilt_rad]
                speeds = [self.limits['lift_joint']['velocity'],
                          min(self.cfg['pan_speed'], self.limits['pan_joint']['velocity']),
                          min(self.cfg['tilt_speed'], self.limits['tilt_joint']['velocity'])]
                self.stream(desired, speeds)
                self.state = 'auto_limited' if command.limited else 'auto_tracking'
                self.message = command.reason
        self.publish_status()


def main():
    rclpy.init()
    node = MastManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # The finite last segment expires even if ROS has already shut down.
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

