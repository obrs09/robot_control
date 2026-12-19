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
        self.side_samples = []
        self.a_bend = None

    def observe_lights(self, stamp, flags, raw):
        """Keep distinct bumper messages, not repeated control ticks."""
        if self.side_samples and stamp<=self.side_samples[-1][0]:
            return
        left, right = max(raw[:2]), max(raw[4:])
        self.side_samples.append((stamp,left,right,tuple(flags)))
        self.side_samples = self.side_samples[-5:]

    def wall_reading(self, now):
        # Require two independent readings. A front/edge flag still overrides
        # this anticipatory controller, as do opposite-side reflections.
        recent=[s for s in self.side_samples if 0<=now-s[0]<=.32]
        if len(recent)<2 or now-recent[-1][0]>.18:
            return 0,0.
        for side,i,j in ((1,2,1),(-1,1,2)):
            threshold=30 if side==self.wall_side else 45
            if all(v[i]>=threshold and v[i]>=2*v[j]+10 and v[j]<45
                   and not any(k.startswith('center_') for k in v[3]) for v in recent[-2:]):
                return side,float(np.median([v[i] for v in recent[-3:]]))
        return 0,0.

    def parallel_wall(self,step,xy,side):
        if not isinstance(self.field,CircularFieldClearance):
            return False
        along=int(np.argmax(abs(self.axis)))
        if abs(self.axis[along])<.999:
            return False
        across=1-along
        toward=-side*self.normal[across]
        lo,hi=self.field.lo,self.field.hi
        edge=lo[:,across] if toward>0 else hi[:,across]
        gap=toward*(edge-step.start[across])
        return bool(np.any((gap>.18)&(gap<.35)&(hi[:,along]-lo[:,along]>.35)
                           &(lo[:,along]<=xy[along])&(xy[along]<=hi[:,along])))

    def wall_frame(self,step,pose,travel,now):
        """Local parallel-wall estimate. Raw wheel pose, step length and goal
        stay independent. Do not estimate absolute range from reflectance."""
        side,power=self.wall_reading(now)
        raw_cross=float((pose[:2]-step.start[:2])@self.normal)
        if not (side and self.parallel_wall(step,pose[:2],side)):
            side=0
        if side and side!=self.wall_side:
            self.wall_side=side
            self.wall_anchor=(travel,raw_cross,power)
            # A consistently dominant right signal contradicts a left-of-
            # centre estimate (and vice versa). Remove only the disagreement.
            if side*(raw_cross-self.wall_shift)>0 and not self.wall_acquired:
                self.wall_shift+=side*min(.025,side*(raw_cross-self.wall_shift))
            self.wall_acquired=True
            self.wall_report=now
        if side:
            d0,c0,p0=self.wall_anchor
            d=travel-d0
            if d>=.055:
                # Along a straight wall, increasing return while odometry says
                # parallel means the nose is drifting in. Learn a small heading
                # bias from the trend, once per distance window, not per tick.
                trend=float(np.clip(math.log(max(power,1.)/p0),-.55,.55))
                estimate=float(np.clip((raw_cross-c0+side*.016*trend)/d,-.10,.10))
                self.wall_bias=.35*self.wall_bias+.65*estimate
                self.wall_windows+=1
                self.wall_anchor=(travel,raw_cross,power)
            self.wall_last=travel
        else:
            self.wall_side=0
        ds=max(0.,min(.04,travel-self.wall_travel))
        self.wall_travel=travel
        if travel-self.wall_last<=.20 or self.wall_windows>=3:
            self.wall_shift=float(np.clip(self.wall_shift+self.wall_bias*ds,-.10,.10))
        elif not side:
            self.wall_bias*=max(0.,1.-ds/.10)
        if self.wall_shift or self.wall_bias:
            pose=pose.copy()
            pose[:2]-=self.wall_shift*self.normal
            pose[2]=normalize_angle(pose[2]-self.wall_bias)
        return pose,side,power,raw_cross

    def corner_lights(self, now):
        samples = [s for s in self.side_samples if 0 <= now-s[0] <= .25]
        if not samples:
            return 'NONE'
        # Raw readings are a steering hint only. A light flag or contact
        # handled by the avoidance node always takes precedence.
        _,left,right,flags = samples[-1]
        if 'center_left' in flags or 'center_right' in flags:
            return 'FRONT'
        l = 'left' in flags or 'front_left' in flags
        r = 'right' in flags or 'front_right' in flags
        if l and r:
            return 'FRONT'
        if 'front_left' in flags or 'front_right' in flags:
            return 'EDGE_RIGHT' if r else 'EDGE_LEFT'
        if r or l:
            return 'RIGHT' if r else 'LEFT'
        if min(left,right) >= 45:
            return 'BOTH'
        if len(samples)>=2 and all(b>=45 and b>=2*a+12 for _,a,b,_ in samples[-2:]):
            return 'RIGHT'
        if len(samples)>=2 and all(a>=45 and a>=2*b+12 for _,a,b,_ in samples[-2:]):
            return 'LEFT'
        return 'NONE'

    def front_detour(self, sample, now):
        """Choose a map-checked pivot. Never request translation into front IR."""
        step = self.leg[self.index]
        if step.kind!='forward_m' or not self.side_samples:
            return None
        stamp,left,right,flags = self.side_samples[-1]
        if not 0<=now-stamp<=.25 or not flags:
            return None
        l = 'left' in flags or 'front_left' in flags
        r = 'right' in flags or 'front_right' in flags
        if l and r:
            return None
        cl,cr = 'center_left' in flags,'center_right' in flags
        if not (cl or cr):
            return None
        if (l and cr and not cl) or (r and cl and not cr):
            return None
        if l or r:
            sides = (-1,) if l else (1,)
        elif cl != cr:
            sides = (-1,) if cl else (1,)
        elif self.active==step.number and self.pass_side:
            sides = (self.pass_side,)
        else:
            sides = (-1,1) if left>=right else (1,-1)
        axis = np.array([math.cos(step.start[2]),math.sin(step.start[2])])
        normal = np.array([-axis[1],axis[0]])
        xy = sample.pose[:2]
        remaining = float((step.end[:2]-xy)@axis)
        if remaining<=.005:
            return None
        for side in sides:
            if (right if side<0 else left)>=45:
                continue
            # Test the displaced lane itself. Adding another offset to an
            # already displaced pose would falsely rule out an open exit.
            cross=float((xy-step.start[:2])@normal)
            for distance in (.025,.020,.015,.010,.005):
                if distance<side*cross-.001:
                    continue
                exit_xy = xy + min(.10,remaining)*axis + (side*distance-cross)*normal
                if self.field.clear(xy,exit_xy,.01) and self.field.clear(exit_xy,step.end[:2],.01):
                    return 'FRONT_LEFT' if side<0 else 'FRONT_RIGHT'
        return None

    def begin(self, leg, now):
        self.leg = leg
        self.ir_state = 'CLEAR'
        self.index = 0
        self.active = None
        self.terminal_recorded = False
        self.skipped_start = False
        self.rejoin_after_turn = False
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
                self.last_side = 'CLEAR'
                self.pass_side = 0
                self.pass_until = -math.inf
                self.edge_cleared = None
                # Remember the physical corner so the return trip can pass
                # the same divider on the same world side, regardless of --west.
                self.a_corner = (step.kind=='forward_m' and self.index>0
                                 and self.leg[self.index-1].kind=='wait_tag'
                                 and self.leg[self.index-1].value=='6'
                                 and self.index+1<len(self.leg)
                                 and self.leg[self.index+1].kind=='turn_deg'
                                 and self.leg[self.index+1].value>0
                                 and self.leg[-1].kind=='dock' and self.leg[-1].value=='a')
                if self.a_corner:
                    self.a_bend = step.end.copy()
                self.a_return = (step.kind=='forward_m' and self.a_bend is not None
                                 and np.linalg.norm(step.start[:2]-self.a_bend[:2])<.001
                                 and math.cos(step.start[2]-self.a_bend[2])<-.99)
                self.outer_wall_until = -math.inf
                self.last_hint = None
                self.next_visual_report = now
                self.stopped_at = None
                self.wheel_yaw = wheel[2]
                self.wheel_turn = self.progress_turn = 0.
                self.turn_progress_at = now
                self.next_report = now+1.
                self.axis = np.array([math.cos(step.start[2]),math.sin(step.start[2])])
                self.normal=np.array([-self.axis[1],self.axis[0]])
                self.wall_side=0
                self.wall_acquired=False
                self.wall_windows=0
                self.wall_travel=self.wall_bias=self.wall_shift=0.
                self.wall_last=-math.inf
                self.wall_report=now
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
            timeout = step.tag_timeout_s or self.cfg.get('tag_wait_timeout_s', 8.0)
            if self.wait_after is not None and capture is not None and capture > self.wait_after:
                record(now, 'route_tag_confirmed', number=step.number, tag=step.value,
                       capture_stamp=capture, stopped_since_stamp=self.wait_after)
            elif (strict and (not step.tag_required or
                  (self.index==0 and self.cfg.get('resume_tag')==step.value)) and self.wait_after is not None
                  and sample.relative_tag and sample.relative_tag['tag']==step.value
                  and sample.relative_tag['stamp']>self.wait_after
                  and 0<=sample.stamp-sample.relative_tag['stamp']<=.5):
                record(now,'route_tag_relative',number=step.number,tag=step.value,
                       reference=sample.relative_tag,waited_s=round(now-self.since,3))
            elif now - self.since < timeout:
                return 0., 0., False
            elif step.tag_required:
                raise RuntimeError(f'route step {step.number}: timed out waiting for a fresh AprilTag {step.value}')
            elif sample.stationary:
                self.skipped_start = step.number == 1
                record(now, 'route_tag_skipped', number=step.number, tag=step.value,
                       reason='optional_timeout', waited_s=round(now-self.since,3))
        elif strict and step.kind == 'forward_m':
            travel = float((wheel[:2]-self.origin[:2]) @ self.wheel_axis)
            pose,wall_side,power,raw_cross=self.wall_frame(step,pose,travel,now)
            offset = pose[:2]-step.start[:2]
            remaining = float((step.end[:2]-pose[:2]) @ self.axis)
            error = normalize_angle(step.start[2]-pose[2])
            cross = float(self.axis[0]*offset[1]-self.axis[1]*offset[0])
            if (abs(error) > .32 or abs(cross) > .08 or abs(raw_cross)>.12
                    or abs(normalize_angle(step.start[2]-sample.pose[2]))>.32 or travel < -.03 or remaining < -.05
                    or travel > step.value+.10 or abs(remaining+travel-step.value)>.10):
                raise RuntimeError(f'route step {step.number}: straight tracking lost, travel={travel:.3f}m '
                                   f'cross={cross:.3f}m yaw_error={math.degrees(error):.1f}deg')
            # Validate a return to the lane, not a long ray at the last measured yaw.
            aim = step.end[:2]-max(0.,remaining-.18)*self.axis
            if not self.field.clear(pose[:2],aim,.01) or not self.field.clear(aim,step.end[:2],.01):
                # A fresh checkpoint can arrive before the second distinct IR
                # sample. Hold zero through that sensor interval only.
                if (now-self.since<.32 and self.side_samples and abs(raw_cross)<.035
                        and 0<=now-self.side_samples[-1][0]<.18 and not self.wall_acquired
                        and max(self.side_samples[-1][1:3])>=45):
                    return 0.,0.,False
                raise RuntimeError(f'route step {step.number}: straight segment blocked by map or field boundary '
                                   f'pose={pose.round(3).tolist()} aim={aim.round(3).tolist()} cross={cross:.3f}m')
            if remaining > min(.005,self.cfg.get('route_xy_tol_m',.005)):
                self.stopped_at = None
                # Predict the swept path before easing away from a side wall.
                # Keep the original segment, its distance and absolute heading.
                ir=self.ir_state
                hint = self.corner_lights(now)
                if hint=='FRONT' and not ir.startswith('FRONT_'):
                    ir=self.front_detour(sample,now)
                    if ir is None:
                        return 0.,0.,False
                elif ir=='CLEAR' and hint.startswith('EDGE_'):
                    ir=hint
                elif ir=='CLEAR' and wall_side:
                    ir='SIDE_RIGHT' if wall_side>0 else 'SIDE_LEFT'
                elif ir=='CLEAR' and hint in ('LEFT','RIGHT'):
                    ir='SIDE_'+hint
                side=1 if ir.endswith('_RIGHT') else -1
                bend = self.a_corner or (self.a_return and travel<.65)
                outer = 'RIGHT' if self.a_corner else 'LEFT'
                if bend and (hint in (outer,'BOTH') or ir.endswith('_'+outer)):
                    self.outer_wall_until = now+.40
                if ir.startswith(('FRONT_','EDGE_','SIDE_')):
                    # Keep the avoidance line until the chassis has passed the
                    # corner. Releasing the IR flag alone does not mean it has.
                    self.pass_side=side
                    self.pass_until=travel+.18
                elif travel>=self.pass_until or hint=='BOTH':
                    self.pass_side=0
                sector=ir if ir!='CLEAR' or not self.pass_side else 'PASS'
                if sector!=self.last_side:
                    self.last_side=sector
                    self.edge_cleared=None
                    event={'CLEAR':'ir_rejoin','PASS':'ir_pass'}.get(sector,'ir_steer')
                    record(now,event,number=step.number,sector=sector,remaining_m=round(remaining,4))
                edge_pass=False
                if ir.startswith(('EDGE_','FRONT_')):
                    # Pivot away first, then follow the displaced line once
                    # front IR is clear. Feedback bounds rotation from the lane.
                    amount=side*error+(.22 if ir.startswith('FRONT_') else .14)
                    rate=min(.25,self.cfg['max_angular_rad_s'],max(.14,2.*amount))
                    if amount>.012 and self.edge_cleared!=ir:
                        return 0.,side*rate,False
                    # A flank light can remain on while the centre is clear.
                    # Only roll past it with live data and a clear swept path.
                    if not ir.startswith('EDGE_') or hint!=ir:
                        return 0.,0.,False
                    self.edge_cleared=ir
                    edge_pass=True
                lateral=0.
                if bend and ir=='CLEAR' and not self.pass_side:
                    # Pass the end of the left divider before easing back.
                    # The offset is measured from the surveyed line, never
                    # accumulated from the current pose. Keep the turn goal.
                    normal=np.array([-self.axis[1],self.axis[0]])
                    fade=min(1.,max(0.,(remaining-.04)/.14 if self.a_corner else (.65-travel)/.18))
                    direction=-1 if self.a_corner else 1
                    if now>=self.outer_wall_until:
                        for distance in (.022,.018,.015,.010,.005):
                            target=aim+direction*distance*fade*normal
                            if (self.field.clear(pose[:2],target,.01)
                                    and self.field.clear(target,step.end[:2],.01)):
                                lateral=direction*distance*fade
                                break
                    if self.last_hint!=hint or now>=self.next_report:
                        record(now,'a_corner',number=step.number,remaining_m=round(remaining,3),
                               cross_m=round(cross,4),target_right_m=round(-lateral,4),light=hint)
                        self.last_hint=hint
                        self.next_report=now+1.
                elif self.pass_side:
                    side=self.pass_side
                    normal=np.array([-self.axis[1],self.axis[0]])
                    for distance in (.025,.020,.015,.010,.005):
                        target=aim+side*distance*normal
                        if self.field.clear(pose[:2],target,.01) and self.field.clear(target,step.end[:2],.01):
                            lateral=side*distance
                            break
                correction=0.
                tag=sample.relative_tag
                if tag and tag['tracking'] and 0<=sample.stamp-tag['stamp']<=.45:
                    correction=float(np.clip(tag['bearing_rad']*.6,-.024,.024))
                    if now>=self.next_visual_report:
                        record(now,'tag_tracking',number=step.number,**tag)
                        self.next_visual_report=now+1.
                if bend or self.pass_side:
                    # The off-centre wall tag is a range reference, not a
                    # target to steer towards while passing the divider.
                    correction=0.
                desired=float(np.clip(math.atan2(lateral-cross,.18)+correction,-.16,.16))
                if self.pass_side:
                    desired=side*max(0.,side*desired)
                follow_wall=wall_side and side==wall_side and ir.startswith('SIDE_')
                if follow_wall:
                    # Regulate actual side return, rather than declaring success
                    # when a fixed map offset has been reached.
                    angle=float(np.clip(.17*math.log(power/34.),0.,.19))
                    if power<85 and remaining<.18:
                        angle=min(angle,.012)
                    desired=side*angle
                    # At a nearly parallel heading, regulate the return instead
                    # of continuously walking across the aisle. Limit the
                    # lookahead by the free space on the opposite side.
                    if power<90 and side*cross>.006:
                        desired=side*min(angle,max(0.,(.012-side*cross)/.10))
                # Reserve room to straighten before either the raw odometry
                # limit or the next turn. Fade the constraint out continuously
                # as the near-wall return strengthens, to avoid oscillation.
                if (self.wall_windows>=4 and abs(raw_cross)>.075 and power<105
                        and not edge_pass and (not self.pass_side or side*raw_cross>0)):
                    sign=math.copysign(1.,raw_cross)
                    budget=max(0.,.110-abs(raw_cross))/max(.10,remaining)
                    blend=min(1.,(105-power)/30.)
                    desired-=sign*blend*max(0.,sign*(desired+self.wall_bias)-budget)
                    if follow_wall:
                        desired=side*max(-.035,side*desired)
                steer=error+desired
                speed = min(self.cfg['max_linear_m_s'],max(.022,1.6*remaining))
                if bend:
                    speed=min(speed,.085 if remaining>.55 else .055)
                    if hint!='NONE' or ir!='CLEAR':
                        speed=min(speed,.035)
                if self.rejoin_after_turn:
                    # Correct the absolute heading while rolling slowly. Never
                    # redefine the lane from the residual angle at the corner.
                    if abs(error) <= math.radians(1.):
                        self.rejoin_after_turn = False
                    else:
                        speed = min(speed,.045)
                if self.pass_side:
                    speed=min(speed,.03 if edge_pass else .065)
                    if side*error>.055:
                        speed=0.
                if follow_wall:
                    if power>=100:
                        speed=min(speed,.035)
                    if power>=180 and side*steer>.04:
                        speed=0.
                if bend or self.pass_side:
                    # Include the current heading over one control/drive latency.
                    nose=pose[:2]+min(.035,remaining)*np.array([math.cos(pose[2]),math.sin(pose[2])])
                    if not self.field.clear(pose[:2],nose,.01):
                        speed=0.
                if abs(steer) > .12:
                    speed = min(speed,.045)
                limit = min(.45,self.cfg['max_angular_rad_s'])
                rate=float(np.clip(3.5*steer,-limit,limit))
                if follow_wall:
                    if side*steer>.012:
                        rate=side*min(limit,max(.15,side*rate))
                    if now>=self.wall_report:
                        record(now,'wall_follow',number=step.number,side='right' if side>0 else 'left',
                               signal=round(power),cross_m=round(cross,4),raw_cross_m=round(raw_cross,4),
                               bias_deg=round(math.degrees(self.wall_bias),2),v=round(speed,3),w=round(rate,3))
                        self.wall_report=now+.75
                if speed==0. and follow_wall and side*error>.055:
                    rate=side*min(limit,max(.15,side*rate))
                elif speed==0. and self.wall_acquired and not edge_pass:
                    # A predicted boundary crossing needs an actual heading
                    # correction even when the servo would round it to zero.
                    toward_lane=normalize_angle(error+math.atan2(-cross,.18))
                    if abs(toward_lane)>.012 and (not follow_wall or power<90):
                        rate=math.copysign(min(limit,max(.15,abs(toward_lane)*2.)),toward_lane)
                return speed,rate,False
            extra = dict(travel_m=round(travel,4), cross_m=round(cross,4))
            if (self.wall_windows>=5 and self.index+1<len(self.leg)
                    and self.leg[self.index+1].kind=='turn_deg'
                    and abs(cross)<.03 and abs(self.wall_bias)<=.10):
                extra.update(wall_windows=self.wall_windows,pre_wall_pose=sample.pose.tolist())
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
                # A wheel increment and an absolute map heading have different origins.
                # Only accept a small residual at rest, after the drive has stopped
                # making progress, with a straight tracking segment immediately ahead.
                following = self.leg[self.index+1] if self.index+1<len(self.leg) else None
                # The drive can sit still under a small reverse command. Use the
                # configured heading budget only for a clear, slow straight exit.
                settle = math.radians(min(4.,self.cfg['dock_yaw_tol_deg']))
                if (following is not None and following.kind=='forward_m' and sample.stationary
                        and now-self.turn_progress_at >= .45 and tol < abs(error) <= settle
                        and abs(math.radians(step.value)-self.wheel_turn) <= settle
                        and abs(self.wheel_turn) >= .9*abs(math.radians(step.value))):
                    # Check the first lookahead even if steering is delayed.
                    exit_xy = pose[:2]+min(.18,following.value)*np.array([math.cos(pose[2]),math.sin(pose[2])])
                    if self.field.clear(pose[:2],exit_xy,.01):
                        extra['completion']='stationary_small_residual'
                        tol = settle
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
            if strict:
                self.rejoin_after_turn = extra.get('completion') == 'stationary_small_residual'
            self.index += 1
        return 0., 0., final
