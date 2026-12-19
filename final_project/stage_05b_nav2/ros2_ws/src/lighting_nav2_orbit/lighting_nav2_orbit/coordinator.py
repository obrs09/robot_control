"""Nav2 action orchestration with target-sector and command ownership gates.

The stage-4 input checks, keyboard arbitration, service/CLI and status are reused.
Automatic driving comes from Nav2 FollowPath and Spin actions.
"""
from copy import deepcopy
import math
import time
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist, Point
from nav_msgs.msg import OccupancyGrid, Path
from nav2_msgs.action import ComputePathToPose, FollowPath, Spin
from builtin_interfaces.msg import Duration
from nav2_msgs.msg import SpeedLimit
from std_msgs.msg import Bool
from tf2_ros import TransformException
from lighting_orbit_control.orbit_node import OrbitController
from lighting_orbit_control.polar import validate_request, check_front_arc
from lighting_nav2_orbit.policy import RESOLUTION, SIZE, ORIGIN, FRONT_LIMIT, policy_grid, path_valid, wrap


class Nav2Orbit(OrbitController):
    def __init__(self):
        super().__init__()
        self.plan_client = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.follow_client = ActionClient(self, FollowPath, '/follow_path')
        self.spin_client = ActionClient(self, Spin, '/spin')
        self.spin_handle, self.turning, self.turn_ready = None, False, False
        self.turn_command, self.turn_at, self.turn_started = (0., 0.), 0., 0.
        self.turns = 0
        self.generation, self.follow_token = 0, 0
        self.plan_handle = self.follow_handle = None
        self.plan_pending, self.follow_ready = False, False
        self.follow_started = 0.
        self.nav_command, self.nav_at = (0., 0.), 0.
        self.localized, self.localized_at = False, 0.
        self.phase, self.goal = 'idle', None
        self.last_plan, self.plan_started, self.plan_good_at = 0., 0., 0.
        self.failed_since = None
        self.low, self.high, self.rmax = -FRONT_LIMIT, FRONT_LIMIT, 4.8
        self.region_radius = self.radius
        self.plans = 0
        self.wall_started = 0.
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/nav2_orbit/sector_map', retained)
        self.path_pub = self.create_publisher(Path, '/nav2_orbit/path', retained)
        self.speed_pub = self.create_publisher(SpeedLimit, '/speed_limit', 1)
        self.create_subscription(Twist, '/nav2/cmd_vel', self.receive_nav, 1)
        self.create_subscription(Twist, '/nav2/turn_cmd_vel', self.receive_turn, 1)
        self.create_subscription(Bool, '/tag_localization/ready', self.receive_localized, retained)
        self.publish_policy()

    def receive_localized(self, msg):
        self.localized, self.localized_at = msg.data, time.monotonic()

    def receive_nav(self, msg):
        if all(math.isfinite(v) for v in (msg.linear.x, msg.angular.z)):
            self.nav_command, self.nav_at = (msg.linear.x, msg.angular.z), time.monotonic()
        else:
            self.finish('stopped', 'invalid_nav2_velocity')

    def map_pose(self):
        tf = self.buffer.lookup_transform('tag_map', 'base_link', Time())
        if not -.05 <= (self.get_clock().now().nanoseconds-Time.from_msg(tf.header.stamp).nanoseconds)/1e9 <= .3:
            raise ValueError('stale_localization_transform')
        x, y = tf.transform.translation.x, tf.transform.translation.y
        return x, y, math.hypot(x, y), math.atan2(y, x)

    def receive_turn(self, msg):
        if all(math.isfinite(v) for v in (msg.linear.x, msg.angular.z)) and abs(msg.linear.x) < .001:
            self.turn_command, self.turn_at = (0., msg.angular.z), time.monotonic()
        else:
            self.finish('stopped', 'invalid_nav2_turn_velocity')

    def inputs_reason(self):
        reason = super().inputs_reason()
        if reason:
            return reason
        if not self.localized or time.monotonic()-self.localized_at > .35:
            return 'tag_localization_unavailable'
        return ''

    def cancel_actions(self):
        self.follow_ready = False
        self.nav_at = 0.
        for handle in (self.plan_handle, self.follow_handle, getattr(self, 'spin_handle', None)):
            if handle is not None:
                handle.cancel_goal_async()
        self.plan_handle = self.follow_handle = None
        self.plan_pending = False
        self.spin_handle, self.turning, self.turn_ready = None, False, False

    def finish(self, state, reason, success=False):
        if hasattr(self, 'generation'):
            self.generation += 1
            self.cancel_actions()
        super().finish(state, reason, success)

    def publish_policy(self):
        msg = OccupancyGrid()
        msg.header.frame_id, msg.header.stamp = 'tag_map', self.get_clock().now().to_msg()
        msg.info.resolution, msg.info.width, msg.info.height = RESOLUTION, SIZE, SIZE
        msg.info.origin.position.x = msg.info.origin.position.y = ORIGIN
        msg.info.origin.orientation.w = 1.
        msg.data = policy_grid(self.region_radius, self.rmax, self.low, self.high).reshape(-1).tolist()
        self.map_pub.publish(msg)
        self.map_at = time.monotonic()

    def pose_goal(self, angle, approaching=False):
        pose = PoseStamped()
        pose.header.frame_id = 'tag_map'
        pose.pose.position.x, pose.pose.position.y = self.radius*math.cos(angle), self.radius*math.sin(angle)
        yaw = angle+math.pi if approaching else angle+self.direction*math.pi/2
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        return pose

    def run_request(self, request, response):
        response.request_id = self.request_id
        if not request.start:
            self.finish('cancelled', 'stop_requested')
            response.accepted, response.message = True, 'Base stopped; lamp tracking remains enabled'
            return response
        try:
            if self.active:
                raise ValueError('An arc is already active; stop it first')
            validate_request(request.radius_m, request.speed_mps, request.angle_rad, request.direction)
            reason = self.inputs_reason()
            if reason:
                raise ValueError(reason)
            if not all(c.server_is_ready() for c in (self.plan_client, self.follow_client, self.spin_client)):
                raise ValueError('Nav2 action servers are not ready')
            if self.aim.pointing_error_rad > math.radians(3.):
                raise ValueError('Wait for lamp alignment')
            self.geometry()  # independent live-tag geometry validation
            _, _, r, theta = self.map_pose()
            if not 1.5 <= r <= 4.5:
                raise ValueError('Initial distance must be 1.5 to 4.5 m')
            check_front_arc(theta, request.angle_rad, request.direction, FRONT_LIMIT-math.radians(2))
            self.radius, self.speed, self.sweep, self.direction = request.radius_m, request.speed_mps, request.angle_rad, request.direction
            self.start_front, self.end_front = theta, theta+self.direction*self.sweep
            self.start_polar = self.normal_yaw+theta
            self.progress, self.front_angle, self.measured_radius = 0., theta, r
            self.anchor = np.array([0., 0., 0.])
            self.path = []
            self.low = max(-FRONT_LIMIT, min(theta, self.end_front)-math.radians(6))
            self.high = min(FRONT_LIMIT, max(theta, self.end_front)+math.radians(6))
            self.rmax = max(self.radius+1.2, r+.2)
            self.region_radius = min(self.radius, r)
            self.phase, self.goal = 'approach', self.pose_goal(theta, approaching=True)
            self.generation += 1
            self.request_id += 1
            self.active, self.complete, self.success = True, False, False
            self.state, self.reason = 'planning_approach', 'Nav2 planning entry to the requested radius'
            self.wall_started = time.monotonic()
            self.last_plan, self.plan_good_at = 0., 0.
            self.failed_since = None
            self.plans = 0
            self.turns = 0
            self.mux.clear()
            self.publish_policy()
            response.accepted, response.request_id = True, self.request_id
            response.message = 'Nav2 finite front arc accepted; obstacle detours stay in the permitted sector'
        except (ValueError, TransformException) as error:
            response.accepted, response.message = False, str(error)
        return response

    def start_plan(self):
        self.plan_pending = True
        self.plan_started = self.last_plan = time.monotonic()
        generation = self.generation
        goal = ComputePathToPose.Goal()
        goal.goal = deepcopy(self.goal)
        goal.goal.header.stamp = self.get_clock().now().to_msg()
        goal.planner_id, goal.use_start = 'GridBased', False
        future = self.plan_client.send_goal_async(goal)

        def accepted(future):
            handle = future.result()
            if generation != self.generation or not self.active:
                if handle.accepted: handle.cancel_goal_async()
                return
            if not handle.accepted:
                self.plan_pending = False
                self.plan_failure('Nav2 rejected planning')
                return
            self.plan_handle = handle
            handle.get_result_async().add_done_callback(lambda f: self.planned(f, generation))
        future.add_done_callback(accepted)

    def plan_failure(self, reason):
        self.follow_ready = False
        self.nav_at = 0.
        if self.follow_handle:
            self.follow_handle.cancel_goal_async()
            self.follow_handle = None
        self.follow_token += 1
        self.output.publish(Twist())
        self.failed_since = self.failed_since or time.monotonic()
        self.state, self.reason = 'waiting_path', reason

    def planned(self, future, generation):
        if generation != self.generation or not self.active:
            return
        self.plan_pending, self.plan_handle = False, None
        result = future.result()
        path = result.result.path
        points = [(p.pose.position.x, p.pose.position.y) for p in path.poses]
        if result.status != GoalStatus.STATUS_SUCCEEDED or path.header.frame_id != 'tag_map' or not path_valid(points, self.region_radius, self.rmax, self.low, self.high):
            self.plan_failure('No valid path inside the permitted front sector')
            return
        self.plan_good_at = time.monotonic()
        self.plans += 1
        self.path_pub.publish(path)
        self.follow_token += 1
        token = self.follow_token
        goal = FollowPath.Goal(path=path, controller_id='FollowPath', goal_checker_id='goal_checker')
        future = self.follow_client.send_goal_async(goal)

        def accepted(future):
            handle = future.result()
            if generation != self.generation or token != self.follow_token or not self.active:
                if handle.accepted: handle.cancel_goal_async()
                return
            if not handle.accepted:
                self.plan_failure('Nav2 rejected path following')
                return
            if not self.follow_ready:
                self.follow_started = time.monotonic()
            self.follow_handle, self.follow_ready = handle, True
            self.state = 'approaching' if self.phase == 'approach' else 'orbiting'
            self.reason = f'Nav2 following a lidar-aware path; plans={self.plans}'
            handle.get_result_async().add_done_callback(lambda f: self.followed(f, generation, token))
        future.add_done_callback(accepted)

    def followed(self, future, generation, token):
        if generation != self.generation or token != self.follow_token or not self.active:
            return
        self.follow_handle, self.follow_ready = None, False
        result = future.result()
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.plan_failure('Nav2 controller stopped; requesting a new path')
        self.last_plan = 0.

    def reorient(self):
        # Keep the lamp visible while switching between reversing outwards and
        # driving inwards: stop FollowPath, then let Nav2 Spin face the target.
        # Both directions of this bounded turn move pan TOWARD its centre.
        self.generation += 1
        self.cancel_actions()
        self.output.publish(Twist())
        self.turning, self.turn_started, self.turn_at = True, time.monotonic(), 0.
        self.turns += 1
        if self.turns > 4:
            raise ValueError('excessive_direction_changes')
        self.state, self.reason = 'reorienting', 'Nav2 turning toward the tag before the lamp pan limit'
        generation = self.generation
        bearing = math.atan2(self.aim.target_base.y, self.aim.target_base.x)
        future = self.spin_client.send_goal_async(Spin.Goal(target_yaw=bearing, time_allowance=Duration(sec=30)))
        def accepted(future):
            handle = future.result()
            if generation != self.generation or not self.active:
                if handle.accepted: handle.cancel_goal_async()
                return
            if not handle.accepted:
                self.finish('stopped', 'Nav2 rejected target-facing turn')
                return
            self.spin_handle, self.turn_ready = handle, True
            handle.get_result_async().add_done_callback(lambda f: done(f, generation))
        def done(future, generation):
            if generation != self.generation or not self.active:
                return
            self.spin_handle, self.turn_ready, self.turning = None, False, False
            if future.result().status != GoalStatus.STATUS_SUCCEEDED:
                self.finish('stopped', 'Nav2 target-facing turn failed')
                return
            self.nav_at, self.last_plan, self.plan_good_at = 0., 0., 0.
            self.failed_since = None
            self.state, self.reason = 'planning_arc', 'Lamp recentred; replanning from the new heading'
        future.add_done_callback(accepted)

    def autonomous_command(self):
        reason = self.inputs_reason()
        if reason:
            raise ValueError(reason)
        self.geometry()
        if abs(self.front_angle) >= math.radians(44):
            raise ValueError('live_tag_front_boundary')
        x, y, r, theta = self.map_pose()
        self.front_angle, self.measured_radius = theta, r
        if abs(theta) >= math.radians(44) or r < self.region_radius-.3 or r > self.rmax+.15:
            raise ValueError('navigation_region_boundary')
        self.progress = self.direction*wrap(theta-self.start_front)
        if self.progress < math.radians(-7):
            raise ValueError('wrong_orbit_direction')
        if time.monotonic()-self.wall_started > 240:
            raise ValueError('nav2_task_timeout')
        if self.turning:
            wall = time.monotonic()
            if wall-self.turn_started > 32.:
                raise ValueError('nav2_turn_timeout')
            if not self.turn_ready or wall-self.turn_at > .3:
                if self.turn_ready and wall-max(self.turn_at, self.turn_started) > 1.:
                    raise ValueError('nav2_turn_command_timeout')
                return 0., 0.
            return 0., float(np.clip(self.turn_command[1], -.35, .35))
        if abs(self.aim.desired_pan_rad) > 2.0:
            self.reorient()
            return 0., 0.
        distance = math.hypot(x-self.goal.pose.position.x, y-self.goal.pose.position.y)
        if distance < .085:
            if self.phase == 'arc' and self.progress >= self.sweep-math.radians(2):
                self.finish('completed', 'Nav2 reached the finite arc endpoint', success=True)
                return 0., 0.
            if self.phase == 'approach':
                self.generation += 1
                self.cancel_actions()
                self.phase, self.goal = 'arc', self.pose_goal(self.end_front)
                self.rmax = self.radius+1.2
                self.region_radius = self.radius
                self.last_plan, self.plan_good_at = 0., 0.
                self.failed_since = None
                self.state, self.reason = 'planning_arc', 'Nav2 planning the finite arc and obstacle detour'
                self.publish_policy()
                return 0., 0.
        self.path.append(Point(x=x, y=y, z=.04))
        self.path = self.path[-5000:]
        wall = time.monotonic()
        if self.failed_since and wall-self.failed_since > 5.:
            raise ValueError('no_safe_front_path')
        if self.plan_pending and wall-self.plan_started > 3.:
            raise ValueError('nav2_planner_timeout')
        if not self.plan_pending and wall-self.last_plan > 1. and wall-self.map_at > .35:
            self.speed_pub.publish(SpeedLimit(speed_limit=self.speed, percentage=False))
            self.start_plan()
        if not self.follow_ready or wall-self.plan_good_at > 2.5:
            return 0., 0.
        if wall-self.nav_at > .3:
            if wall-max(self.nav_at, self.follow_started) > .6:
                raise ValueError('nav2_command_timeout')
            return 0., 0.
        v, w = self.nav_command
        if abs(v)+abs(w) > .001:
            self.failed_since = None
        factor = min(1., self.speed/max(abs(v), .001), .4/max(abs(w), .001))
        return v*factor, w*factor

    def tick(self):
        wall, now = time.monotonic(), self.get_clock().now().nanoseconds
        if self.active and (wall-self.last_tick_wall > .35 or now < self.last_clock):
            self.finish('stopped', 'controller_timer_or_clock_reset')
        self.last_tick_wall, self.last_clock = wall, now
        v, w = 0., 0.
        if self.active:
            try:
                v, w = self.autonomous_command()
            except (ValueError, TransformException) as error:
                # Short asynchronous TF / image gaps hold zero; loss of a tag,
                # navigation permission or a boundary ends the task immediately.
                reason = str(error) if isinstance(error, ValueError) else 'transform_unavailable'
                transient = reason in {'stale_target', 'stale_aim', 'stale_mast', 'mast_not_tracking',
                    'waiting_for_transform', 'waiting_for_target_transform', 'transform_unavailable',
                    'tag_localization_unavailable', 'image_timeout', 'stale_image', 'transform_timeout'}
                if transient:
                    self.paused_at = self.paused_at or wall
                    if wall-self.paused_at > .6:
                        self.finish('stopped', reason)
                else:
                    self.finish('stopped', reason)
            else:
                self.paused_at = None
        else:
            v, w = self.mux.output(wall, self.stopped is False)
        output = Twist(); output.linear.x, output.angular.z = v, w
        self.output.publish(output)
        self.publish_status(v, w)

    def publish_status(self, linear, angular):
        # Stage-4 marker renderer draws in odom; stage 5B uses tag_map paths.
        anchor = self.anchor
        self.anchor = None
        super().publish_status(linear, angular)
        self.anchor = anchor


def main():
    rclpy.init(); node = Nav2Orbit()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
