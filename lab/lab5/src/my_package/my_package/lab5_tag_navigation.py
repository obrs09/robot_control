"""A-frame odometry, capture-time landmark observations and a single left turn."""
import math
from collections import deque

import numpy as np

from my_package.lab5_math import inverse, matrix_from_pose, normalize_angle, planar, planar_inverse, xytheta


TAG_IDS = (1, 2, 3)


def spatial(pose):
    out = np.eye(4)
    out[:2, :2] = pose[:2, :2]
    out[:2, 3] = pose[:2, 2]
    return out


def floor_pose(transform):
    return planar(transform[0, 3], transform[1, 3], math.atan2(transform[1, 0], transform[0, 0]))


def bounded(value, limit):
    return max(-limit, min(limit, value))


class OdomHistory:
    def __init__(self):
        self.samples = deque()
        self.origin = None

    def add(self, stamp, x, y, yaw):
        if self.samples and stamp <= self.samples[-1][0]:
            return
        pose = planar(x, y, yaw)
        if self.origin is None:
            self.origin = planar_inverse(pose)
        self.samples.append((stamp, self.origin @ pose))
        while len(self.samples) > 2 and self.samples[1][0] < stamp - 2_000_000_000:
            self.samples.popleft()

    def at(self, stamp):
        if not self.samples or not self.samples[0][0] <= stamp <= self.samples[-1][0]:
            return None
        prev_t, prev = self.samples[0]
        for t, pose in self.samples:
            if t == stamp:
                return pose
            if t > stamp:
                if t - prev_t > 500_000_000:
                    return None
                fraction = (stamp - prev_t) / (t - prev_t)
                x, y, a = xytheta(prev)
                x1, y1, b = xytheta(pose)
                return planar(x + fraction*(x1-x), y + fraction*(y1-y),
                              a + fraction*normalize_angle(b-a))
            prev_t, prev = t, pose
        return None


class TagNavigation:
    def __init__(self, camera, target, turn_distance, after_turn, max_approach):
        self.camera = camera
        self.target = target
        self.turn_distance = turn_distance
        self.after_turn = after_turn
        self.max_approach = max_approach
        self.odom = OdomHistory()
        self.alignment = np.eye(3)
        self.alignments = deque()
        self.maps = {}
        self.counts = dict.fromkeys(TAG_IDS, 0)
        self.first_stamps = {}
        self.last_correction = -1
        self.target_fix = None
        self.phase = 'APPROACH'
        self.trigger = None
        self.turn_start = self.turn_goal = None
        self.turn_finished_deg = None
        self.exit_start = None
        self.exit_progress = 0.0
        self.still_since = None
        self.max_age = .35

    def observe(self, tag, stamp, tf, capture_odom):
        relative = self.camera @ matrix_from_pose(tf)
        at_capture = next((a for t,a in reversed(self.alignments) if t <= stamp), None)
        predicted = capture_odom if at_capture is None else at_capture @ capture_odom
        candidate = spatial(predicted) @ relative
        # The turn uses the direct relative measurement, independently of global map drift.
        if tag == self.target and relative[0, 3] > 0:
            if self.target_fix is None or stamp > self.target_fix[0]:
                self.target_fix = (stamp, capture_odom, relative)
        if tag not in self.maps:
            self.maps[tag] = candidate
            self.first_stamps[tag] = stamp
            decision = 'initialized'
        else:
            vision = floor_pose(self.maps[tag] @ inverse(relative))
            dx, dy, da = xytheta(planar_inverse(predicted) @ vision)
            if math.hypot(dx, dy) > .40 or abs(da) > .45:
                return 'map_jump_rejected', relative[0, 3], candidate
            if stamp > max(self.last_correction, self.first_stamps[tag]):
                self.alignment = vision @ planar_inverse(capture_odom)
                self.last_correction = stamp
                self.alignments.append((stamp,self.alignment))
                while len(self.alignments)>1 and self.alignments[1][0]<stamp-2_000_000_000:
                    self.alignments.popleft()
                decision = 'corrected'
            else:
                decision = 'matched'
        self.counts[tag] += 1
        return decision, relative[0, 3], candidate

    def approach_limit_reached(self, wheel_odom):
        return (self.phase == 'APPROACH' and
                math.hypot(wheel_odom[0, 2], wheel_odom[1, 2]) >= self.max_approach)

    def exit_displacement(self, wheel_odom):
        dx = wheel_odom[0, 2] - self.exit_start[0]
        dy = wheel_odom[1, 2] - self.exit_start[1]
        c, s = math.cos(self.turn_goal), math.sin(self.turn_goal)
        return float(c*dx + s*dy), float(-s*dx + c*dy)

    def step(self, now_ns, wheel_odom, stationary, odom_stamp=None):
        """Commands are only consumed when the ROS node grants a fresh motion lease."""
        x, y, yaw = xytheta(wheel_odom)
        if self.phase == 'APPROACH':
            if self.approach_limit_reached(wheel_odom):
                self.phase = 'APPROACH_LIMIT'
                return 0., 0., self.phase
            speed = .08
            if self.target_fix is not None:
                stamp, capture, relative = self.target_fix
                if now_ns-stamp > self.max_age*1e9 or now_ns < stamp:
                    return 0., 0., 'WAIT_TARGET'
                tag_now = spatial(planar_inverse(wheel_odom) @ capture) @ relative
                forward = float(tag_now[0, 3])
                if forward <= 0:
                    return 0., 0., 'WAIT_TARGET'
                if forward <= self.turn_distance:
                    self.trigger = dict(tag_id=self.target, tf_stamp_ns=stamp, decision_ns=now_ns,
                                        observed_forward_m=float(relative[0, 3]), forward_m=forward)
                    self.turn_start, self.turn_goal = yaw, normalize_angle(yaw + math.pi/2)
                    self.phase = 'TURN_LEFT'
                    return 0., 0., self.phase
                speed = min(speed, max(.02, .65*(forward-self.turn_distance)))
            # Follow A's initial straight line. Wheel odometry measures its length;
            # a recognized landmark can also correct the A-frame heading and cross-track error.
            _, lateral, heading = xytheta(self.alignment @ wheel_odom)
            error = normalize_angle(-heading - bounded(lateral, .25))
            return speed*max(0., math.cos(error)) if abs(error)<.55 else 0., bounded(1.6*error,.35), self.phase
        if self.phase == 'TURN_LEFT':
            error = normalize_angle(self.turn_goal-yaw)
            if abs(error) > math.radians(2):
                return 0., math.copysign(min(.4, max(.08, 1.5*abs(error))), error), self.phase
            self.turn_finished_deg = math.degrees(normalize_angle(yaw-self.turn_start))
            self.exit_start = (x, y)
            self.phase = 'FORWARD_AFTER_TURN'
            return 0., 0., self.phase
        if self.phase == 'FORWARD_AFTER_TURN':
            self.exit_progress, lateral = self.exit_displacement(wheel_odom)
            remaining = self.after_turn-self.exit_progress
            if remaining > min(.01, .10*self.after_turn):
                error = normalize_angle(self.turn_goal-yaw-bounded(lateral,.25))
                return min(.08,max(.018,.8*remaining)) if abs(error)<.55 else 0., bounded(1.6*error,.35), self.phase
            self.phase = 'STOPPING'
        if self.phase == 'STOPPING':
            # Require multiple wheel measurements to confirm the base has settled.
            measured_at = now_ns if odom_stamp is None else odom_stamp
            if not stationary:
                self.still_since = None
            elif self.still_since is None:
                self.still_since = measured_at
            elif measured_at-self.still_since >= 350_000_000:
                self.phase = 'COMPLETE'
        return 0., 0., self.phase
