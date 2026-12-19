"""Held-button circular motion around one stationary, operator-ranged subject."""
import math
import sys
from typing import NamedTuple
from statistics import median
from pathlib import Path

from arc_detour import Detour, MAX_RADIUS, MIN_RADIUS, plan_detour
from lamp_sync import finite
from person_view import FRAME_AGE, MissedPerson, PersonView, exposure_pose, rotate, wrap
from roomba import WHEEL_SPAN_MM

try:
    from arc_polar import circle_command  # Flat installation on the Pi.
except ImportError:
    pkg = (Path(__file__).resolve().parents[2] / "stage_04_orbit_and_aim/ros2_ws/src/lighting_orbit_control")
    if pkg.is_dir():
        sys.path.append(str(pkg))
    try:
        from lighting_orbit_control.polar import circle_command
    except ImportError:
        circle_command = None

HOLD_TIME = .52
POSITION_HOLD = .50


class RadialCommand(NamedTuple):
    linear: float
    angular: float
    bearing_error: float


class ManualArc(PersonView):
    """One lease's setup, locked centre, odometric progress and current press."""
    def __init__(self, reference=None):
        super().__init__()
        if circle_command is None:
            raise ValueError("缺少圆弧控制或安装几何文件")
        self.center = None
        self.detour = None
        self.reference = reference  # (odometry epoch, original centre), retained for changing radius.
        self.lock_id = self.radius = self.estimate = self.last_angle = None
        self.sweep = 0.
        self.hold = self.direction = self.speed = None
        self.deadline = 0.
        self.position_until = -math.inf
        self.miss = None
        self.aligning = True
        self.align_deg = self.pan_gap = None
        self.camera_limited = False
        self.invalid_lock = False
        self.note = ""

    def release(self):
        if self.miss is not None:
            self.sights.clear()
            self.aim = self.miss = None
            self.problem = "请等待新的有效人体观测"
        self.hold = self.direction = self.speed = None
        self.deadline = 0.
        self.align_deg = self.pan_gap = None
        self.camera_limited = False

    @property
    def motion_until(self):
        # A fresh empty frame proves camera liveness, never a new location.
        frame = self.miss[0] if self.miss else self.last_capture
        return min(self.position_until, frame+FRAME_AGE)

    @property
    def aim_until(self):
        return self.motion_until if self.miss else super().aim_until

    def update(self, base, camera_sample, obs, layout, tray, now, after):
        """All inputs are cached observations. This method never drives an output."""
        self.updated = now
        try:
            try:
                changed = self.base_pose(base, now)
            except ValueError:
                self.reference = None
                if self.center is not None:
                    self.invalid_lock = True
                raise
            if changed:
                if self.reference is not None and self.reference[0] != self.epoch:
                    self.reference = None
                if self.center is not None:
                    self.invalid_lock = True
            if self.invalid_lock:
                raise ValueError("圆心参考已失效，请解锁并重新量距")
            if self.center is not None:
                dx, dy = self.pose[0]-self.center[0], self.pose[1]-self.center[1]
                angle = math.atan2(dy, dx)
                self.sweep += math.degrees(wrap(angle-self.last_angle))
                self.last_angle = angle
                self.estimate = math.hypot(dx, dy)
                if self.detour:
                    bearing = wrap(math.atan2(-dy, -dx) - self.pose[2])
                    self.detour.update(self.sweep, self.estimate, bearing, base)
                elif abs(self.estimate-self.radius) > .25:
                    self.invalid_lock = True
                    raise ValueError("估算半径偏差超过 0.25 m，请重新就位")
            if obs and obs.get("arc_box_check")=="unconfirmed":
                raise ValueError("人体框突然缩小，复核未通过，请保持原位并重新按")
            if self.hold is not None and now >= self.motion_until:
                raise ValueError("0.5 秒没有新的有效定位，请松手重新按" if now >= self.position_until
                                 else "人体观测已过期，请松手重新按")
            previous = self.last_capture
            try:
                sight = self.observe(camera_sample, obs, layout, tray, now, after)
            except MissedPerson:
                if (self.hold is None or self.center is None or self.aim is None or
                        len(self.sights)!=3 or self.problem or obs["capture"]<=previous or
                        obs["sequence"]==self.last_sequence):
                    raise
                key = (obs["capture"],obs["sequence"])
                if self.miss and key!=self.miss and (key[0]<=self.miss[0] or key[1]==self.miss[1]):
                    raise ValueError("人体曝光时间回退，请松手重新按")
                self.miss = key
                return  # Keep the original world point, not the old wheel speeds.
            if self.miss and (sight.capture<=self.miss[0] or self.last_sequence==self.miss[1]):
                raise ValueError("人体曝光时间回退，请松手重新按")
            if self.center is not None:
                dx, dy = self.center[0]-sight.origin[0], self.center[1]-sight.origin[1]
                distance = dx*sight.ray[0] + dy*sight.ray[1]
                cross = abs(dx*sight.ray[1] - dy*sight.ray[0])
                # Apparent size is only a consistency check, never a metric range reading.
                if (distance <= 0 or cross > .28 or
                        not .63 <= sight.box_height*distance/self.locked_size <= 1.55):
                    raise ValueError("人体与锁定站位不符，请核对圆心")
                self.aim = sight.at(distance)
            if sight.capture > previous:
                self.position_until = now+POSITION_HOLD
                self.miss = None
            self.problem = ""
        except ValueError as exc:
            self.miss = None
            self.position_until = -math.inf
            self.sights.clear()
            self.aim = None
            self.problem = str(exc)

    def lock(self, radius, seq, base, now, detour=None):
        if self.center is not None:
            raise ValueError("请先停车解锁，再修改半径")
        if not finite(radius) or not MIN_RADIUS <= radius <= MAX_RADIUS:
            raise ValueError("实测半径须在 1.5 至 3.5 m 之间")
        if base.get("requested_wheels") != [0, 0] or base.get("direction") or base.get("zero_pending"):
            raise ValueError("请先停稳底盘")
        route = None
        if detour is not None:
            route = Detour(plan_detour(radius, detour))
            if detour.get("checked") is not True:
                raise ValueError("请先核对整条绕行通道和终点净空")
            if base.get("arc_guard") or base.get("guard"):
                raise ValueError(base.get("arc_guard") or base["guard"])
        if self.problem:
            raise ValueError(self.problem)
        if len(self.sights) < 3 or now-self.sights[0].capture > 2.:
            raise ValueError("等待同一站立者的三次新曝光")
        if any(math.dist(s.axle, self.pose[:2]) > .015 for s in self.sights):
            raise ValueError("请停稳后等待三次人体曝光")
        points = [sight.at_radius(radius) for sight in self.sights]
        x, y, z = (sum(p[i] for p in points)/len(points) for i in range(3))
        if any(math.hypot(p[0]-x, p[1]-y) > .12 for p in points):
            raise ValueError("人体方位尚未稳定，请保持站位")
        if self.reference is not None:
            original = self.reference[1]
            if math.dist((x, y), original) > .12 or abs(math.dist(self.pose[:2], original)-radius) > .12:
                raise ValueError("请保持原站位，把车移到新实测半径后再锁定")
            x, y = original
        # Scale the box at each exposure by the lens-to-centre distance.
        # Never calibrate from a short last frame or mixed partial/full boxes.
        sizes = [s.box_height*math.hypot(x-s.origin[0], y-s.origin[1]) for s in self.sights]
        reference = median(sizes)
        if not all(.80*reference <= h <= 1.25*reference for h in sizes):
            raise ValueError("三帧人体框高度不稳定，请等待完整人体框后再锁定")
        if route and abs(math.dist(self.pose[:2], (x, y)) - radius) > .015:
            raise ValueError("绕行起点半径与实测值不一致，请重新就位")
        self.detour = route
        self.locked_size = reference
        self.radius, self.lock_id = float(radius), seq
        self.center, self.aim = (x, y), (x, y, z)
        self.estimate = math.hypot(self.pose[0]-x, self.pose[1]-y)
        self.last_angle = math.atan2(self.pose[1]-y, self.pose[0]-x)
        self.note = ""

    def waiting_for_turn(self, base):
        return (self.hold is not None and self.detour is not None and self.detour.next_stage
                and base.get("zero_pending") and not base.get("last_zero_reason")
                and not base.get("stop_unconfirmed"))

    def wheels(self, direction, speed):
        if direction not in ("cw", "ccw") or type(speed) is not int or not 25 <= speed <= 150:
            raise ValueError("无效的圆弧方向或速度")
        x, y, heading = self.pose
        bx, by = rotate(self.center[0]-x, self.center[1]-y, -heading)
        sign = 1 if direction == "ccw" else -1
        target = self.radius
        bearing = math.atan2(by, bx)
        radial = False
        if self.detour:
            target, speed = self.detour.steering(direction, self.estimate, bearing, speed)
            if not speed:
                self.aligning = True
                self.align_deg = self.pan_gap = None
                self.camera_limited = False
                return 0, 0
            radial = self.detour.stage == "radial"
        if radial:
            # Head towards the subject, correcting lateral drift on the entry ray.
            desired = sign * math.atan(5 * (self.detour.plan.start - self.detour.s))
            error = wrap(bearing-desired)
            command = RadialCommand(speed/1000, 1.2*error, error)
        else:
            command = circle_command(bx, by, target, speed/1000, sign)
        if self.aligning and abs(command.bearing_error) <= math.radians(5):
            self.aligning = False
        if abs(command.bearing_error) > math.radians(20):
            self.aligning = True
        self.camera_limited = False
        self.align_deg = self.pan_gap = None
        if self.aligning:
            # A pivot has no forward velocity. The orbit feedforward would
            # otherwise nearly cancel the final correction on a tight circle.
            if radial:
                command = command._replace(linear=0.)
            else:
                command = circle_command(bx, by, target, speed/1000, sign, align=True)
            yaw_rate = command.angular
            # Reverse through the front, even when this is the longer turn.
            if not radial and sign*bearing < 0:
                yaw_rate = math.copysign(abs(yaw_rate), bearing)
            angle = abs(math.degrees(command.bearing_error))
            self.align_deg = 360-angle if yaw_rate*command.bearing_error < 0 else angle
            # Compare the locked centre in the current axle frame to the latest
            # commanded pan, not to the pixel offset from an older exposure.
            pan = self.camera_history[-1][1][0]
            gap = math.degrees(wrap(bearing-math.radians(pan)))
            self.pan_gap = abs(gap)
            opening = gap*yaw_rate < 0
            if opening and abs(gap) >= 36:
                raise ValueError("相机落后过多，请等人体回到画面中间再重新按")
            # Budget 10 degrees of additional turn during image latency and
            # servo settling. Slow further only if the turn opens the gap.
            limit = min(.20, math.radians(10)/(.4+max(0.,self.updated-self.last_capture)))
            if opening:
                limit *= max(.30, min(1., (32-abs(gap))/22))
                self.camera_limited = limit < .19
            turn = math.copysign(min(abs(yaw_rate),limit),yaw_rate)*WHEEL_SPAN_MM/2
        else:
            if self.detour and self.detour.plan.compact:
                pan = self.camera_history[-1][1][0]
                if abs(math.degrees(wrap(bearing - math.radians(pan)))) > 36:
                    raise ValueError("相机未跟上紧凑转向，请等人体回到画面后重新按")
            turn = command.angular*WHEEL_SPAN_MM/2
        linear = command.linear*1000
        left, right = linear-turn, linear+turn
        scale = min(1., speed/max(1., abs(left), abs(right)))
        return round(left*scale), round(right*scale)

    def state(self):
        route = self.detour.state() if self.detour else None
        if route and self.invalid_lock:
            route.update(phase="里程失效", blocked=True, finished=False, failure=self.problem)
        return dict(mode="arc", lock_id=self.lock_id, radius_m=self.radius, adjusting=self.reference is not None,
                    detour=route,
                    using_last=self.miss is not None,
                    position_left_ms=max(0,round(1000*(self.motion_until-self.updated))) if self.miss else None,
                    estimated_m=round(self.estimate, 3) if self.estimate is not None else None,
                    sweep_deg=round(self.sweep, 1), direction=self.direction,
                    align_deg=round(self.align_deg,1) if self.align_deg is not None else None,
                    pan_gap_deg=round(self.pan_gap,1) if self.pan_gap is not None else None,
                    camera_limited=self.camera_limited,
                    aligning=bool(self.hold and self.aligning), ready=not self.problem and len(self.sights) == 3,
                    reason=self.problem, last_stop=self.note)
