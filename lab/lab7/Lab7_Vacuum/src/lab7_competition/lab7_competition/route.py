"""Compile operator-entered distances, turns and loading stops into fixed map targets."""
from dataclasses import dataclass
import math

import numpy as np

from .lab5_math import normalize_angle
from .navigation import FieldClearance, approach_xy, angular_velocity


@dataclass
class Step:
    number: int
    kind: str
    value: object
    start: np.ndarray
    end: np.ndarray
    tag_required: bool = True
    tag_timeout_s: float = None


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
        for leg in self.legs:
            for step in leg:
                if not field.clear(step.start[:2], step.end[:2]):
                    raise ValueError(f'route step {step.number} ({step.kind} {step.value}): '
                                     'segment crosses a wall or the field boundary, including vehicle clearance')
        if not any(course.crossed(s.start[:2], s.end[:2]) for s in self.legs[-1]):
            raise ValueError('The final route leg must cross map.finish_line toward its endpoint')


class RouteFollower:
    def __init__(self, field, cfg):
        self.field, self.cfg = field, cfg

    def begin(self, leg, now):
        self.leg = leg
        self.index = 0
        self.active = None
        self.terminal_recorded = False
        self.goal = leg[-1].end
        self.since = now

    def command(self, sample, now, record):
        step = self.leg[self.index]
        pose = sample.pose
        if self.active != step.number:
            self.active, self.since = step.number, now
            self.wait_after = None
            self.last_yaw = pose[2]
            self.turned = normalize_angle(pose[2] - step.start[2])
            record(now, 'route_step_start', number=step.number, command=step.kind, value=step.value)

        if step.kind == 'wait_tag':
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
                record(now, 'route_tag_skipped', number=step.number, tag=step.value, reason='optional_timeout')
        elif step.kind == 'turn_deg':
            self.turned += normalize_angle(pose[2] - self.last_yaw)
            self.last_yaw = pose[2]
            error = math.radians(step.value) - self.turned
            if abs(error) > math.radians(min(1., self.cfg['dock_yaw_tol_deg'])):
                return 0., angular_velocity(error, self.cfg), False
        else:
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
            return 0., 0., False
        final = self.index == len(self.leg) - 1
        if not self.terminal_recorded:
            record(now, 'route_step_done', number=step.number, command=step.kind, value=step.value,
                   pose=pose.tolist(), goal=step.end.tolist())
        if final:
            self.terminal_recorded = True
        else:
            self.index += 1
        return 0., 0., final
