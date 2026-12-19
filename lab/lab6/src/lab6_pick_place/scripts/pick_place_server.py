#!/usr/bin/env python3
"""ROS 2 pick-and-place Action using a fixed AprilTag-to-base calibration."""

from collections import deque
from dataclasses import dataclass
from datetime import datetime, timezone
import json
from pathlib import Path
from threading import Lock
import time

from geometry_msgs.msg import PoseStamped
import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from lab6_pick_place.action import PickPlace
from lab6_pick_place.msg import CubeDetection
from grasp_geometry import (
    Pose, TagToBase, base_pose, quaternion_rotation, tool_orientation, vector,
    vector_arg, waypoints,
)


class GoalCanceled(Exception):
    pass


def xyz(point):
    return vector([point.x, point.y, point.z], 3, 'XYZ (m)')


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


@dataclass(frozen=True)
class RobotState:
    received: float
    tcp: Pose
    joints: list
    tcp_offset: list
    mode: int
    state: int
    queue: int
    error: int

    @property
    def idle(self):
        return self.state in (0, 2) and self.queue == 0

    def as_dict(self):
        return {
            'tcp': self.tcp.as_dict(), 'joints_rad': self.joints,
            'tcp_offset_xyz_mm_rpy_rad': self.tcp_offset, 'mode': self.mode,
            'state': self.state, 'command_queue': self.queue, 'controller_error': self.error,
        }


class RunLog:
    def __init__(self, directory, goal_id):
        root = Path(directory).expanduser().resolve()
        root.mkdir(parents=True, exist_ok=True)
        self.path = root / f'pick_place_{goal_id}.jsonl'
        self.stream = self.path.open('x', encoding='utf-8', buffering=1)
        self.start = time.monotonic()
        self.sent_command = False
        self.sequence_complete = False

    def event(self, event, **fields):
        row = {'event': event, 'utc': datetime.now(timezone.utc).isoformat(),
               'elapsed_s': round(time.monotonic() - self.start, 6), **fields}
        self.stream.write(json.dumps(row, allow_nan=False) + '\n')

    def close(self):
        self.stream.close()


class PickPlaceServer(Node):
    def __init__(self):
        super().__init__('pick_place_server')
        defaults = {
            'base_frame': 'link_base', 'tag_frame': 'tag_left',
            'base_from_tag_xyz_m': '', 'base_from_tag_quat_xyzw': '',
            'tcp_rpy_rad': '', 'grasp_offset_z_m': '', 'travel_z_m': '',
            'workspace_min_m': '', 'workspace_max_m': '',
            'cube_detection_topic': '/stereo/cube_detection',
            'log_dir': '~/lab6_pick_logs', 'arm_ns': '/ufactory',
            'enable_motion': False, 'verify_place': True,
            'travel_speed_mm_s': 25.0, 'descent_speed_mm_s': 12.0,
            'acceleration_mm_s2': 150.0, 'gripper_settle_s': 1.0,
            'position_tolerance_m': 0.005, 'orientation_tolerance_rad': 0.04,
            'placement_tolerance_m': 0.025, 'vision_spread_m': 0.012,
            'vision_max_age_s': 0.8, 'vision_timeout_s': 4.0,
            'controller_max_age_s': 0.9, 'service_timeout_s': 4.0, 'step_timeout_s': 30.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.cfg = {name: self.get_parameter(name).value for name in defaults}
        for name, value in defaults.items():
            if isinstance(value, float) and not (np.isfinite(self.cfg[name]) and self.cfg[name] > 0):
                raise ValueError(f'{name} must be positive and finite.')
        self.base = self.cfg['base_frame']
        self.tag = self.cfg['tag_frame']
        if not self.base or not self.tag or self.base == self.tag:
            raise ValueError('Provide distinct, nonempty robot base and AprilTag frame names.')

        self.data_lock = Lock()
        self.goal_lock = Lock()
        self.busy = False
        self.detections = deque(maxlen=32)
        self.robot = None
        self.clients = {}
        self.action_group = ReentrantCallbackGroup()
        self.cube_sub = self.create_subscription(
            CubeDetection, self.cfg['cube_detection_topic'], self.on_cube, 10,
        )
        if self.cfg['enable_motion']:
            self.setup_lite6_driver()
        self.server = ActionServer(
            self, PickPlace, '/pick_place_cube', self.execute,
            goal_callback=self.on_goal, cancel_callback=self.on_cancel,
            callback_group=self.action_group,
        )
        mode = 'physical motion enabled per goal' if self.cfg['enable_motion'] else 'dry-run only'
        self.get_logger().info(f'/pick_place_cube ready ({mode}). Logs: {self.cfg["log_dir"]}')

    def setup_lite6_driver(self):
        from xarm_msgs.msg import RobotMsg
        from xarm_msgs.srv import Call, MoveCartesian, SetInt16

        prefix = self.cfg['arm_ns'].strip('/')
        prefix = f'/{prefix}' if prefix else ''
        endpoints = {
            'move': (MoveCartesian, 'set_position'),
            'open': (Call, 'open_lite6_gripper'),
            'close': (Call, 'close_lite6_gripper'),
            'stop': (SetInt16, 'set_state'),
        }
        for key, (service, name) in endpoints.items():
            path = f'{prefix}/{name}'
            self.clients[key] = (self.create_client(service, path), service, path)
        self.arm_sub = self.create_subscription(
            RobotMsg, f'{prefix}/robot_states', self.on_robot, qos_profile_sensor_data,
        )

    def on_cube(self, msg):
        if msg.header.frame_id != self.tag:
            return
        try:
            coordinates = xyz(msg.position)
            pixels_l = vector(msg.left_pixel, 2, 'Left pixel').tolist()
            pixels_r = vector(msg.right_pixel, 2, 'Right pixel').tolist()
            errors = vector(msg.reprojection_error_px, 2, 'Reprojection error').tolist()
        except ValueError:
            return
        image_stamp = stamp_ns(msg.header.stamp)
        with self.data_lock:
            if image_stamp and self.detections and self.detections[-1]['image_stamp_ns'] == image_stamp:
                return
            self.detections.append({
                'received': time.monotonic(), 'image_stamp_ns': image_stamp,
                'frame': self.tag, 'xyz_m': coordinates.tolist(),
                'left_pixel': pixels_l, 'right_pixel': pixels_r, 'reprojection_error_px': errors,
            })

    def on_robot(self, msg):
        try:
            pose = vector(msg.pose, 6, 'Robot TCP pose')
            joints = vector(msg.angle, 6, 'Robot joint angles').tolist()
            offset = vector(msg.offset, 6, 'Robot TCP offset').tolist()
        except ValueError:
            return
        snapshot = RobotState(time.monotonic(), Pose(pose[:3] / 1000, pose[3:]),
                              joints, offset, msg.mode, msg.state, msg.cmdnum, msg.err)
        with self.data_lock:
            self.robot = snapshot

    def on_goal(self, _request):
        with self.goal_lock:
            if self.busy:
                return GoalResponse.REJECT
            self.busy = True
        return GoalResponse.ACCEPT

    def on_cancel(self, _goal):
        return CancelResponse.ACCEPT

    @staticmethod
    def check_goal(goal):
        if goal.is_cancel_requested:
            raise GoalCanceled('Canceled by client.')
        if not rclpy.ok():
            raise RuntimeError('ROS shutdown during the action.')

    def calibration(self):
        p = self.cfg['base_from_tag_xyz_m']
        q = self.cfg['base_from_tag_quat_xyzw']
        if not p and not q:
            return None
        return TagToBase(vector_arg(p, 3, 'base_from_tag_xyz_m'),
                         quaternion_rotation(vector_arg(q, 4, 'base_from_tag_quat_xyzw')))

    def stable_detection(self, goal, after=None):
        deadline = time.monotonic() + self.cfg['vision_timeout_s']
        while time.monotonic() < deadline:
            self.check_goal(goal)
            floor = time.monotonic() - self.cfg['vision_max_age_s']
            if after is not None:
                floor = max(floor, after)
            now_ns = self.get_clock().now().nanoseconds
            # Also check image age so a stale ROS queue cannot look like a new observation.
            max_age_ns = self.cfg['vision_max_age_s'] * 1e9
            with self.data_lock:
                recent = [s for s in self.detections if s['received'] >= floor and
                          (not s['image_stamp_ns'] or abs(now_ns - s['image_stamp_ns']) <= max_age_ns)][-3:]
            if len(recent) == 3:
                points = np.array([item['xyz_m'] for item in recent])
                center = np.median(points, axis=0)
                if np.max(np.linalg.norm(points - center, axis=1)) <= self.cfg['vision_spread_m']:
                    evidence = [{k: v for k, v in item.items() if k != 'received'} for item in recent]
                    return center, evidence
            time.sleep(0.05)
        raise ValueError('No three fresh, consistent cube detections in the AprilTag frame.')

    def pose_in_base(self, point, orientation, frame, transform):
        return base_pose(point, orientation, frame, self.base, self.tag, transform)

    def read_targets(self, goal, transform, log):
        request = goal.request
        orientation = None
        if request.use_latest_detection:
            if request.align_cube_yaw:
                raise ValueError('This stereo detector supplies XYZ only. Use align_cube_yaw=false.')
            pick_input, evidence = self.stable_detection(goal)
            pick_frame = self.tag
            log.event('vision_input', samples=evidence, median_xyz_tag_m=pick_input.tolist())
        else:
            pick_input = xyz(request.cube_pose.pose.position)
            pick_frame = request.cube_pose.header.frame_id
            if request.align_cube_yaw:
                q = request.cube_pose.pose.orientation
                orientation = quaternion_rotation([q.x, q.y, q.z, q.w])
        place_input = xyz(request.place_point.point)
        place_frame = request.place_point.header.frame_id
        pick, orientation = self.pose_in_base(pick_input, orientation, pick_frame, transform)
        place, _ = self.pose_in_base(place_input, None, place_frame, transform)
        log.event('targets', base_frame=self.base, pick_input_frame=pick_frame,
                  pick_input_xyz_m=pick_input.tolist(), place_input_frame=place_frame,
                  place_input_xyz_m=place_input.tolist(), cube_xyz_base_m=pick.tolist(),
                  place_xyz_base_m=place.tolist(),
                  cube_quat_base_xyzw=None if orientation is None else orientation.as_quat().tolist())
        return pick, place, orientation

    def current_robot(self):
        with self.data_lock:
            state = self.robot
        if state is None or time.monotonic() - state.received > self.cfg['controller_max_age_s']:
            raise RuntimeError('No recent Lite 6 robot_states message.')
        if state.error or state.mode != 0 or state.state not in (0, 1, 2):
            raise RuntimeError(f'Controller is not ready (mode={state.mode}, state={state.state}, error={state.error}).')
        return state

    def check_hardware(self, goal):
        for client, _, path in self.clients.values():
            deadline = time.monotonic() + self.cfg['service_timeout_s']
            while not client.service_is_ready():
                self.check_goal(goal)
                if time.monotonic() >= deadline:
                    raise RuntimeError(f'Missing driver service {path}. Check the Lite 6 namespace and service config.')
                time.sleep(0.1)
        state = self.current_robot()
        if not state.idle:
            raise RuntimeError('The robot must be idle with an empty command queue before accepting a trajectory.')
        return state

    def numeric_param(self, name):
        try:
            value = float(self.cfg[name])
        except (TypeError, ValueError) as error:
            raise ValueError(f'Set {name} to a number in metres.') from error
        if not np.isfinite(value):
            raise ValueError(f'{name} must be finite.')
        return value

    def workspace_bounds(self, physical):
        low, high = self.cfg['workspace_min_m'], self.cfg['workspace_max_m']
        if not physical and not low and not high:
            return None
        low = vector_arg(low, 3, 'workspace_min_m')
        high = vector_arg(high, 3, 'workspace_max_m')
        if np.any(low >= high):
            raise ValueError('Each minimum workspace coordinate must be below its maximum.')
        return low, high

    def stamped_pose(self, pose):
        message = PoseStamped()
        message.header.frame_id = self.base
        message.header.stamp = self.get_clock().now().to_msg()
        p, q = message.pose.position, message.pose.orientation
        p.x, p.y, p.z = map(float, pose.xyz)
        q.x, q.y, q.z, q.w = map(float, pose.quat)
        return message

    def feedback(self, goal, step, index, count, actual=None):
        message = PickPlace.Feedback()
        message.stage, message.step = step.stage, step.name
        message.completed_steps, message.total_steps = index, count
        message.has_tcp_target = step.target is not None
        message.has_tcp_measurement = actual is not None
        message.tcp_position_error_m = float('nan')
        if step.target is not None:
            message.target_tcp = self.stamped_pose(step.target)
        if actual is not None:
            message.actual_tcp = self.stamped_pose(actual.tcp)
            message.joint_angles_rad = actual.joints
            if step.target is not None:
                message.tcp_position_error_m = step.target.errors(actual.tcp)[0]
        goal.publish_feedback(message)

    def service_call(self, key, request, goal, log):
        self.check_goal(goal)
        self.current_robot()
        client, _, path = self.clients[key]
        log.event('driver_request', service=path,
                  target_xyz_mm_rpy_rad=list(request.pose) if key == 'move' else None,
                  speed_mm_s=float(request.speed) if key == 'move' else None)
        log.sent_command = True
        future = client.call_async(request)
        deadline = time.monotonic() + self.cfg['service_timeout_s']
        while not future.done():
            self.check_goal(goal)
            if time.monotonic() >= deadline:
                raise RuntimeError(f'Timeout calling {path}.')
            time.sleep(0.05)
        response = future.result()
        log.event('driver_response', service=path, ret=int(response.ret), message=response.message)
        if response.ret != 0:
            raise RuntimeError(f'{path} failed (ret={response.ret}): {response.message}')

    def move(self, goal, step, index, count, log):
        request = self.clients['move'][1].Request()
        request.pose = [*map(float, step.target.xyz * 1000), *map(float, step.target.rpy)]
        slow = step.name in ('descend_to_cube', 'at_release')
        request.speed = self.cfg['descent_speed_mm_s' if slow else 'travel_speed_mm_s']
        request.acc = self.cfg['acceleration_mm_s2']
        request.wait, request.radius, request.motion_type = False, -1.0, 0
        self.service_call('move', request, goal, log)

        arrived_after = time.monotonic()
        deadline = arrived_after + self.cfg['step_timeout_s']
        last_sample, report_after, settled = 0.0, 0.0, 0
        while time.monotonic() < deadline:
            self.check_goal(goal)
            state = self.current_robot()
            position_error, angle_error = step.target.errors(state.tcp)
            if time.monotonic() >= report_after:
                self.feedback(goal, step, index, count, state)
                log.event('motion_sample', step=step.name, measured=state.as_dict(),
                          position_error_m=position_error, orientation_error_rad=angle_error)
                report_after = time.monotonic() + 0.2
            if state.received >= arrived_after and state.received != last_sample:
                last_sample = state.received
                at_target = (state.idle and position_error <= self.cfg['position_tolerance_m']
                             and angle_error <= self.cfg['orientation_tolerance_rad'])
                settled = settled + 1 if at_target else 0
                if settled >= 2:
                    return state, position_error, angle_error
            time.sleep(0.04)
        raise RuntimeError(f'Timeout waiting for the TCP to settle at {step.name}.')

    def grip(self, goal, step, log):
        request = self.clients[step.gripper][1].Request()
        self.service_call(step.gripper, request, goal, log)
        deadline = time.monotonic() + self.cfg['gripper_settle_s']
        while time.monotonic() < deadline:
            self.check_goal(goal)
            self.current_robot()
            time.sleep(0.04)
        return self.current_robot()

    def stop_arm(self, log):
        client, service_type, path = self.clients['stop']
        try:
            request = service_type.Request()
            request.data = 4
            commanded_at = time.monotonic()
            deadline = commanded_at + self.cfg['service_timeout_s']
            future = client.call_async(request)
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.05)
            if not future.done() or future.result().ret != 0:
                raise RuntimeError('Driver stop service did not acknowledge.')
            while time.monotonic() < deadline:
                with self.data_lock:
                    state = self.robot
                if state is not None and state.received >= commanded_at and state.state == 4:
                    log.event('stop', service=path, confirmed=True)
                    return True
                time.sleep(0.05)
            raise RuntimeError('No fresh STOP-state feedback.')
        except Exception as error:
            log.event('stop', service=path, confirmed=False, reason=str(error))
            self.get_logger().error('Controller stop unconfirmed. Use the station stop control.')
            return False

    def run_sequence(self, goal, steps, result, log):
        count = len(steps)
        for index, step in enumerate(steps):
            self.check_goal(goal)
            log.event('step_started', stage=step.stage, step=step.name, gripper=step.gripper,
                      target=None if step.target is None else step.target.as_dict())
            self.get_logger().info(f'{index + 1}/{count} {step.stage}: {step.name}')
            self.feedback(goal, step, index, count)
            state, position_error, angle_error = None, None, None
            if not result.dry_run:
                if step.target is None:
                    state = self.grip(goal, step, log)
                else:
                    state, position_error, angle_error = self.move(goal, step, index, count, log)
            self.feedback(goal, step, index + 1, count, state)
            log.event('step_finished', step=step.name, position_error_m=position_error,
                      orientation_error_rad=angle_error, measured=None if state is None else state.as_dict())
            if step.name == 'at_release' and position_error is not None:
                result.release_tcp_position_error_m = position_error
                result.release_tcp_orientation_error_rad = angle_error
        log.sequence_complete = True

    def verify_placement(self, goal, desired, transform, result, log):
        if not self.cfg['verify_place']:
            return
        verified_after = time.monotonic()
        center_tag, evidence = self.stable_detection(goal, after=verified_after)
        center_base = transform.point(center_tag)
        error = float(np.linalg.norm(desired - center_base))
        result.final_pose_error_m = error
        result.placement_verified = error <= self.cfg['placement_tolerance_m']
        log.event('placement_measurement', expected_cube_xyz_m=desired.tolist(),
                  measured_cube_xyz_m=center_base.tolist(), samples=evidence, error_m=error,
                  tolerance_m=self.cfg['placement_tolerance_m'], verified=result.placement_verified)
        if not result.placement_verified:
            raise RuntimeError(f'Placement vision error {error * 1000:.1f} mm exceeds tolerance.')

    def execute(self, goal):
        result = PickPlace.Result()
        result.dry_run = goal.request.dry_run or not self.cfg['enable_motion']
        result.final_pose_error_m = float('nan')
        result.release_tcp_position_error_m = float('nan')
        result.release_tcp_orientation_error_rad = float('nan')
        log = None
        status = 'aborted'
        try:
            log = RunLog(self.cfg['log_dir'], bytes(goal.goal_id.uuid).hex())
            result.log_path = str(log.path)
            log.event('goal', dry_run=result.dry_run, use_latest_detection=goal.request.use_latest_detection,
                      align_cube_yaw=goal.request.align_cube_yaw, settings=self.cfg)
            self.check_goal(goal)
            transform = self.calibration()
            if not result.dry_run and self.cfg['verify_place'] and transform is None:
                raise ValueError('Visual placement verification needs the AprilTag-to-base calibration.')
            pick, place, cube_r = self.read_targets(goal, transform, log)
            taught = vector_arg(self.cfg['tcp_rpy_rad'], 3, 'tcp_rpy_rad')
            orientation = tool_orientation(taught, cube_r, goal.request.align_cube_yaw)
            z_offset = self.numeric_param('grasp_offset_z_m')
            travel_z = self.numeric_param('travel_z_m')
            bounds = self.workspace_bounds(not result.dry_run)
            start = None if result.dry_run else self.check_hardware(goal)
            if start is not None:
                log.event('initial_robot_state', measured=start.as_dict())
            steps = waypoints(pick, place, z_offset, travel_z, orientation,
                              current=None if start is None else start.tcp, bounds=bounds)
            self.run_sequence(goal, steps, result, log)
            if not result.dry_run:
                self.verify_placement(goal, place, transform, result, log)
            self.check_goal(goal)
            if result.dry_run:
                result.message = 'Dry run completed; planned waypoints recorded.'
            elif result.placement_verified:
                result.message = 'Robot sequence completed and cube placement verified by vision.'
            else:
                result.message = 'Robot sequence completed; visual cube placement verification disabled.'
            result.success = True
            status = 'succeeded'
        except Exception as error:
            result.message = str(error)
            if isinstance(error, GoalCanceled):
                status = 'canceled'
            if log is not None and log.sent_command and not log.sequence_complete:
                try:
                    confirmed = self.stop_arm(log)
                except Exception:
                    confirmed = False
                if not confirmed:
                    result.message += ' Controller stop unconfirmed; use the station stop control.'
            self.get_logger().warn(result.message)
        finally:
            if log is not None:
                try:
                    log.event('result', status=status, success=result.success,
                              dry_run=result.dry_run, placement_verified=result.placement_verified,
                              message=result.message,
                              final_pose_error_m=None if np.isnan(result.final_pose_error_m) else result.final_pose_error_m,
                              release_tcp_position_error_m=None if np.isnan(result.release_tcp_position_error_m)
                              else result.release_tcp_position_error_m,
                              release_tcp_orientation_error_rad=None if np.isnan(result.release_tcp_orientation_error_rad)
                              else result.release_tcp_orientation_error_rad)
                except OSError as error:
                    self.get_logger().error(f'Could not write final log: {error}')
                    status, result.success = 'aborted', False
                    result.message += f' Log write failed: {error}'
                finally:
                    try:
                        log.close()
                    except OSError as error:
                        status, result.success = 'aborted', False
                        result.message += f' Log close failed: {error}'
            try:
                if status == 'succeeded':
                    goal.succeed()
                elif status == 'canceled':
                    goal.canceled()
                else:
                    goal.abort()
            finally:
                with self.goal_lock:
                    self.busy = False
        return result


def main(args=None):
    rclpy.init(args=args)
    node = None
    executor = MultiThreadedExecutor(num_threads=4)
    try:
        node = PickPlaceServer()
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.server.destroy()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
