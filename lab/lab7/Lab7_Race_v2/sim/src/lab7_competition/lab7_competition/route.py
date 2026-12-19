"""Compile operator-entered distances, turns and loading stops into fixed map targets."""
from dataclasses import dataclass
import math

import numpy as np

from .lab5_math import normalize_angle
from .navigation import CircularFieldClearance, FieldClearance, approach_xy, angular_velocity


@dataclass
class Step:
    number: int
    kind: str
    value: object
    start: np.ndarray
    end: np.ndarray
    tag_required: bool = True
    tag_timeout_s: float = None


def corner_chord(incoming, outgoing, field, limit):
    """Trim both legs only when the full inflated footprint fits across the corner."""
    vertex = incoming.end[:2]
    u = (vertex - incoming.start[:2]) / incoming.value
    v = (outgoing.end[:2] - vertex) / outgoing.value
    trim = min(limit, .40*incoming.value, .40*outgoing.value)
    while trim >= .04:
        before, after = vertex-trim*u, vertex+trim*v
        if field.clear(before, after, -.008):
            return before, after, trim
        trim -= .01
    return None


def route_points(leg):
    points = [leg[0].start[:2]]
    for step in leg:
        if step.kind == 'drive_path':
            points.extend(np.asarray(step.value['points'])[1:])
        elif step.kind == 'forward_m':
            points.append(step.end[:2])
    return points


def race_leg(leg, field, limit):
    """Preserve checkpoints, U-turns and docks. Join only adjacent forward commands."""
    output = []
    i = 0
    while i < len(leg):
        first = leg[i]
        i += 1
        if first.kind != 'forward_m':
            output.append(first)
            continue
        current = first
        points = [first.start[:2].tolist()]
        cuts = []
        while i < len(leg):
            entry = leg[i]
            if entry.kind == 'forward_m':
                current = entry
                i += 1
                continue
            if (entry.kind != 'turn_deg' or not 20 <= abs(entry.value) <= 100 or
                    i+1 >= len(leg) or leg[i+1].kind != 'forward_m'):
                break
            chord = corner_chord(current, leg[i+1], field, limit)
            if chord is None:
                break
            before, after, trim = chord
            points.extend([before.tolist(), after.tolist()])
            cuts.append({'turn_step':entry.number, 'trim_m':round(trim,4)})
            current = leg[i+1]
            i += 2
        if current is first:
            output.append(first)
        else:
            points.append(current.end[:2].tolist())
            if not all(field.clear(np.array(a),np.array(b)) for a,b in zip(points,points[1:])):
                raise ValueError(f'Unsafe race path starting at step {first.number}')
            output.append(Step(first.number, 'drive_path', {'points':points,'cuts':cuts},
                               first.start, current.end))
    return output


class Route:
    def __init__(self, commands, start, stations, mobile):
        if not isinstance(commands, list) or not commands:
            raise ValueError('route must be a nonempty list of single commands')
        self.legs = []
        self.order = []
        pose = start.copy()
        leg = []
        tags = {str(key) for key in mobile.get('tag_world_poses', {})}
        for number, entry in enumerate(commands, 1):
            if not isinstance(entry, dict) or len(entry) != 1:
                raise ValueError(f'route step {number}: write exactly one command')
            kind, value = next(iter(entry.items()))
            end = pose.copy()
            tag_required, tag_timeout = True, None
            if kind in ('forward_m', 'turn_deg'):
                if type(value) not in (int, float) or not math.isfinite(value):
                    raise ValueError(f'route step {number}: {kind} needs a finite number')
                if kind == 'forward_m':
                    if value <= 0:
                        raise ValueError(f'route step {number}: forward_m must be positive')
                    end[:2] += value * np.array([math.cos(pose[2]), math.sin(pose[2])])
                else:
                    end[2] = normalize_angle(pose[2] + math.radians(value))
            elif kind == 'wait_tag':
                if isinstance(value, dict):
                    if 'id' not in value or set(value) - {'id', 'required', 'timeout_s'}:
                        raise ValueError(f'route step {number}: wait_tag accepts id, required and timeout_s')
                    tag_required = value.get('required', True)
                    tag_timeout = value.get('timeout_s')
                    if not isinstance(tag_required, bool) or (tag_timeout is not None and
                            (type(tag_timeout) not in (int,float) or not math.isfinite(tag_timeout) or tag_timeout <= 0)):
                        raise ValueError(f'route step {number}: invalid tag wait options')
                    value = value['id']
                if type(value) not in (str, int) or mobile['localization'] != 'odom_tags' or str(value) not in tags:
                    raise ValueError(f'route step {number}: wait_tag needs odom_tags and a mapped TF frame {value!r}')
                value = str(value)
            elif kind == 'dock':
                if not isinstance(value, str) or value not in stations or value in self.order:
                    raise ValueError(f'route step {number}: unknown or repeated station {value!r}')
                self.order.append(value)
            elif kind == 'finish':
                if value is not True or number != len(commands):
                    raise ValueError('finish: true must be the last route step')
            else:
                raise ValueError(f'route step {number}: unknown command {kind!r}')
            leg.append(Step(number, kind, value, pose, end, tag_required, tag_timeout))
            pose = end
            if kind in ('dock', 'finish'):
                self.legs.append(leg)
                leg = []
        if leg or not self.legs or self.legs[-1][-1].kind != 'finish':
            raise ValueError('End the route with finish: true')
        if len(self.order) != 3 or set(self.order) != set(stations):
            raise ValueError('The route needs one dock for each of the three stations')
        self.docks = {leg[-1].value: leg[-1].end.copy() for leg in self.legs[:-1]}
        self.finish = pose

    def validate_field(self, course):
        field = FieldClearance(course)
        circular = CircularFieldClearance(course)
        for leg in self.legs:
            for step in leg:
                if step.kind == 'drive_path':
                    points = np.asarray(step.value['points'])
                    clear = all(circular.clear(a,b) for a,b in zip(points,points[1:]))
                else:
                    clear = field.clear(step.start[:2], step.end[:2])
                if not clear:
                    raise ValueError(f'route step {step.number} ({step.kind} {step.value}): '
                                     'segment crosses a wall or the field boundary, including vehicle clearance')
        cut = course.mobile.get('corner_cut_m', 0.)
        if type(cut) not in (int, float) or not math.isfinite(cut) or cut < 0:
            raise ValueError('mobile.corner_cut_m must be a finite, nonnegative distance')
        if cut:
            self.legs = [race_leg(leg, circular, cut) for leg in self.legs]
        points = route_points(self.legs[-1])
        if not any(course.crossed(a,b) for a,b in zip(points,points[1:])):
            raise ValueError('The final route leg must cross map.finish_line toward its endpoint')


class RouteFollower:
    def __init__(self, field, cfg):
        self.field, self.cfg = field, cfg

    def begin(self, leg, now):
        self.leg = leg
        self.index = 0
        self.active = None
        self.terminal_recorded = False
        self.skipped_start = False
        self.goal = leg[-1].end
        self.since = now

    def follow_path(self, step, pose):
        xy = pose[:2]
        last = len(self.path)-1
        # Pass intermediate points without stopping if the next segment is already visible.
        while self.vertex < last and np.linalg.norm(self.path[self.vertex]-xy) <= .075:
            if not self.field.clear(xy, self.path[self.vertex+1]):
                break
            self.vertex += 1
        previous, target = self.path[self.vertex-1], self.path[self.vertex]
        delta = target-xy
        distance = np.linalg.norm(delta)
        tolerance = self.cfg.get('route_xy_tol_m', self.cfg['dock_xy_tol_m'])
        if self.vertex == last and distance <= tolerance:
            error = normalize_angle(step.end[2]-pose[2])
            if abs(error) > math.radians(min(1., self.cfg['dock_yaw_tol_deg'])):
                return 0., angular_velocity(error, self.cfg)
            return None
        if not self.field.clear(xy, target, .01):
            if np.linalg.norm(xy-previous) > .10 or not self.field.clear(xy,previous,.01):
                detail = (f' pose={np.round(pose,3).tolist()} waypoint={target.round(3).tolist()}')
                if isinstance(self.field, CircularFieldClearance):
                    detail += (f' clearance={self.field.distance(xy,target):.3f}m'
                               f' required={self.field.radius-.01:.3f}m')
                raise RuntimeError(f'route step {step.number}: corrected pose has no clear path to waypoint' + detail)
            return approach_xy(previous-xy, pose[2], self.cfg)
        # Steer toward a short lookahead on the actual segment, limiting corner tracking error.
        segment = target-previous
        length = np.linalg.norm(segment)
        along = np.dot(xy-previous,segment)/length
        aim = previous+segment*(np.clip(along+.12,0,length)/length)
        heading = math.atan2(aim[1]-xy[1],aim[0]-xy[0])
        error = normalize_angle(heading-pose[2])
        speed = min(self.cfg['max_linear_m_s'], 1.5*distance if self.vertex==last else max(.10,1.5*distance))
        cross_track = np.linalg.norm(xy-previous-along*segment/length)
        if self.skipped_start and self.vertex == 1 and self.index == 1:
            # Give steering time to settle when the start landmark was unavailable.
            speed = min(speed, .12 + .25*max(0., along))
            if cross_track > .010:
                speed = min(speed, .08)
        # Limit sideways travel as a diagonal rejoins the lane. At full speed the
        # robot can cross the centreline before its yaw catches up.
        lane_error = normalize_angle(math.atan2(segment[1],segment[0])-pose[2])
        if self.vertex > 1 and self.vertex % 2 and along >= -.04 and abs(lane_error) > .10:
            speed = min(speed, .045)
        if abs(error) >= 1.0:
            speed = 0.
        else:
            speed *= math.cos(error)**2
        return speed, float(np.clip(3.5*error,-self.cfg['max_angular_rad_s'],self.cfg['max_angular_rad_s']))

    def command(self, sample, now, record):
        step = self.leg[self.index]
        pose = sample.pose
        strict = self.cfg.get('straight_test', False)
        wheel = sample.odom_pose if strict else pose
        if strict and (wheel is None or not np.isfinite(wheel).all()):
            raise RuntimeError('Straight test needs fresh wheel odometry')
        extra = {}
        if self.active != step.number:
            self.active, self.since = step.number, now
            self.wait_after = None
            self.last_yaw = pose[2]
            self.turned = normalize_angle(pose[2] - step.start[2])
            if strict:
                self.origin = wheel.copy()
                self.stopped_at = None
                self.wheel_yaw = wheel[2]
                self.wheel_turn = self.progress_turn = 0.
                self.turn_progress_at = now
                self.next_report = now+1.
                self.axis = np.array([math.cos(step.start[2]),math.sin(step.start[2])])
                self.wheel_axis = np.array([math.cos(wheel[2]),math.sin(wheel[2])])
            if step.kind == 'drive_path':
                self.path, self.vertex = np.asarray(step.value['points']), 1
            record(now, 'route_step_start', number=step.number, command=step.kind, value=step.value)

        if step.kind == 'drive_path':
            motion = self.follow_path(step, pose)
            if motion is not None:
                return motion[0], motion[1], False
        elif step.kind == 'wait_tag':
            if not sample.stationary:
                self.wait_after = None
            elif self.wait_after is None:
                self.wait_after = sample.stamp
            capture = sample.tag_stamps.get(step.value)
            if self.wait_after is not None and capture is not None and capture > self.wait_after:
                record(now, 'route_tag_confirmed', number=step.number, tag=step.value,
                       capture_stamp=capture, stopped_since_stamp=self.wait_after)
            elif now - self.since < (step.tag_timeout_s or self.cfg.get('tag_wait_timeout_s', 8.0)):
                return 0., 0., False
            elif step.tag_required:
                raise RuntimeError(f'route step {step.number}: timed out waiting for a fresh AprilTag {step.value}')
            elif sample.stationary:
                self.skipped_start = step.number == 1
                record(now, 'route_tag_skipped', number=step.number, tag=step.value, reason='optional_timeout')
        elif strict and step.kind == 'forward_m':
            offset = pose[:2]-step.start[:2]
            travel = float((wheel[:2]-self.origin[:2]) @ self.wheel_axis)
            remaining = float((step.end[:2]-pose[:2]) @ self.axis)
            error = normalize_angle(step.start[2]-pose[2])
            cross = float(self.axis[0]*offset[1]-self.axis[1]*offset[0])
            if (abs(error) > .32 or abs(cross) > .08 or travel < -.03 or remaining < -.05
                    or travel > step.value+.10 or abs(remaining+travel-step.value)>.10):
                raise RuntimeError(f'route step {step.number}: straight tracking lost, travel={travel:.3f}m '
                                   f'cross={cross:.3f}m yaw_error={math.degrees(error):.1f}deg')
            # Validate a return to the lane, not a long ray at the last measured yaw.
            aim = step.end[:2]-max(0.,remaining-.18)*self.axis
            if not self.field.clear(pose[:2],aim,.01) or not self.field.clear(aim,step.end[:2],.01):
                raise RuntimeError(f'route step {step.number}: straight segment blocked by map or field boundary '
                                   f'pose={pose.round(3).tolist()} aim={aim.round(3).tolist()} cross={cross:.3f}m')
            if remaining > min(.005,self.cfg.get('route_xy_tol_m',.005)):
                self.stopped_at = None
                # Fixed lookahead avoids a sharp turn at the endpoint.
                steer = error-float(np.clip(math.atan2(cross,.18),-.16,.16))
                speed = min(self.cfg['max_linear_m_s'],max(.022,1.6*remaining))
                if abs(steer) > .12:
                    speed = min(speed,.045)
                limit = min(.45,self.cfg['max_angular_rad_s'])
                return speed, float(np.clip(3.5*steer,-limit,limit)), False
            extra = dict(travel_m=round(travel,4), cross_m=round(cross,4))
        elif step.kind == 'turn_deg':
            self.turned += normalize_angle(pose[2] - self.last_yaw)
            self.last_yaw = pose[2]
            error = math.radians(step.value) - self.turned
            tol = math.radians(min(1., self.cfg['dock_yaw_tol_deg']))
            if strict:
                self.wheel_turn += normalize_angle(wheel[2]-self.wheel_yaw)
                self.wheel_yaw = wheel[2]
                if abs(self.wheel_turn-self.progress_turn) >= math.radians(.3):
                    self.progress_turn, self.turn_progress_at = self.wheel_turn, now
                extra = dict(turned_deg=round(math.degrees(self.wheel_turn),2),
                             error_deg=round(math.degrees(error),2),stationary=bool(sample.stationary))
                if now >= self.next_report:
                    record(now,'turn_progress',number=step.number,**extra)
                    self.next_report = now+1.
                if now-self.turn_progress_at>4. and (abs(error)>tol or not sample.stationary):
                    raise RuntimeError(f'route step {step.number}: turn stalled for 4s {extra}')
            if abs(error) > tol:
                self.stopped_at = None
                rate = angular_velocity(error, self.cfg)
                if strict:
                    # The real drive can stall at very small wheel speeds.
                    rate = math.copysign(min(self.cfg['max_angular_rad_s'],max(.08,abs(rate))),error)
                return 0., rate, False
        elif strict and step.kind in ('dock','finish'):
            delta = float(np.linalg.norm(step.end[:2]-pose[:2]))
            angle = abs(math.degrees(normalize_angle(step.end[2]-pose[2])))
            if delta>self.cfg['dock_xy_tol_m'] or angle>self.cfg['dock_yaw_tol_deg']:
                raise RuntimeError(f'route step {step.number}: {step.kind} off target by {delta:.3f}m, {angle:.1f}deg')
        elif not strict:
            delta = step.end[:2] - pose[:2]
            tolerance = (self.cfg.get('route_xy_tol_m',self.cfg['dock_xy_tol_m'])
                         if step.kind == 'forward_m' else self.cfg['dock_xy_tol_m'])
            if np.linalg.norm(delta) > tolerance:
                if not self.field.clear(pose[:2], step.end[:2], .01):
                    # A tag fix during a turn can put the base slightly short of the corner.
                    # Regain that corner only if it is nearby and the approach has full path clearance.
                    corner = step.start[:2] - pose[:2]
                    if (step.kind != 'forward_m' or not tolerance < np.linalg.norm(corner) <= .10
                            or not self.field.clear(pose[:2], step.start[:2], .01)):
                        raise RuntimeError(f'route step {step.number}: corrected pose has no clear path to its endpoint')
                    delta = corner
                v, w = approach_xy(delta, pose[2], self.cfg)
                return v, w, False
            if step.kind in ('dock', 'finish'):
                error = normalize_angle(step.end[2] - pose[2])
                if abs(error) > math.radians(self.cfg['dock_yaw_tol_deg']):
                    return 0., angular_velocity(error, self.cfg), False

        if not sample.stationary:
            self.stopped_at = None
            return 0., 0., False
        if strict and step.kind in ('forward_m','turn_deg'):
            if self.stopped_at is None:
                self.stopped_at = sample.stamp
            if sample.stamp-self.stopped_at < .20:
                return 0., 0., False
        final = self.index == len(self.leg) - 1
        if not self.terminal_recorded:
            record(now, 'route_step_done', number=step.number, command=step.kind, value=step.value,
                   pose=pose.tolist(), goal=step.end.tolist(), **extra)
        if final:
            self.terminal_recorded = True
        else:
            self.index += 1
        return 0., 0., final
