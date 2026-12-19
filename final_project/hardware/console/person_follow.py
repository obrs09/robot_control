"""Measure one upright person on a level floor and regulate horizontal axle spacing."""
import math
from statistics import median

from lamp_sync import finite
from person_view import (FRAME_AGE, MIN_BODY_SLOPE_SPAN, MissingLandmarks,
                         PersonView, WaitingExposure, rotate)
from roomba import WHEEL_SPAN_MM


# Provisional limits for a single upright subject on a level floor (metres).
ANKLE_HEIGHT_TOLERANCE = .04
ANKLE_DROP_FRACTION = .25
MAX_LATERAL_GAP = .20
MAX_RANGE_GAP = .50
# At small calibrated drops the ankle's pixel uncertainty dominates the drop.
MIN_DROP_FOR_RELATIVE_CHECK = .075
MIN_SHOULDER_SLOPE = .10
STILL_SHOULDER_M = .01
SPAN_JITTER_M = .04
SAMPLE_WINDOW = 2.
CALIBRATION_TIMEOUT = 12.


class FollowSession(PersonView):
    """Shared stop, goal and wheel control for visual ranging sessions."""
    def __init__(self):
        super().__init__()
        self.goal = 3.
        self.reference_m = None
        self.lock_id = self.run_id = None
        self.estimate = self.bearing = self.point = None
        self.point_stamp = self.deadline = 0.
        self.speed = 75
        self.closing = False
        self.note = ""
        self.pending = None
        self.stationary = False

    def release(self):
        self.pending = None
        self.run_id = None
        self.deadline = 0.
        self.closing = False

    def check_stopped(self, base):
        if (base.get("direction") or base.get("zero_pending") or
                (not self.stationary and base.get("requested_wheels") != [0, 0])):
            raise ValueError("请先停稳底盘")

    def awaiting_frame(self, now):
        return bool(self.sights and now-self.last_capture > FRAME_AGE)

    def set_goal(self, distance):
        if self.run_id is not None:
            raise ValueError("请先暂停底盘，再调整跟随距离")
        if not finite(distance) or not 1.5 <= distance <= 4.:
            raise ValueError("目标间距须在 1.5 至 4 m 之间")
        self.goal = float(distance)

    @staticmethod
    def check_reference(reference):
        if not finite(reference) or not 1. <= reference <= 5.:
            raise ValueError("请输入卷尺实测的当前水平距离（1 至 5 m）")

    def motion(self):
        if self.stationary:
            return (0, 0), "仅相机预览"
        if self.estimate is None:
            return (0, 0), "等待测距"
        return self._regulate(self.estimate-self.goal)

    def _regulate(self, error, prediction=0.):
        if error < -.15:
            return (0, 0), "人靠近，原地等待"
        if error <= .07 or error+prediction <= (.07 if self.closing else .18):
            return (0, 0), "保持间距"
        # A few pixels of box jitter or the lens offset at centre should not
        # alternate the faster wheel when the subject is straight ahead.
        turn = 0. if abs(self.bearing)<math.radians(1.) else max(-.30, min(.30, 1.4*self.bearing))*WHEEL_SPAN_MM/2
        turning = abs(self.bearing) >= math.radians(22)
        forward = 0. if turning else min(self.speed, 650*(error+prediction))*math.cos(self.bearing)
        left, right = forward-turn, forward+turn
        scale = min(1., self.speed/max(1., abs(left), abs(right)))
        return (round(left*scale), round(right*scale)), "原地对准人" if turning else "向前跟随"


class PersonFollow(FollowSession):
    """Legacy landmark estimator retained for offline experiment replay."""
    def __init__(self):
        super().__init__()
        self.heights = None
        self.landmark_gap = False

    def invalidate(self, reason):
        if self.pending or self.heights is not None:
            self.note = reason + "，请重新标定"
        self.pending = None
        self.heights = self.lock_id = self.point = self.aim = None
        self.reference_m = None
        self.estimate = self.bearing = None
        self.landmark_gap = False
        self.sights.clear()
        self.problem = reason

    def update(self, base, camera_sample, obs, layout, tray, now, after):
        self.updated = now
        if self.pending and now >= self.pending[0]:
            self.pending = None
            self.note = "标定超时，请核对站姿后重试"
        if self.heights is None:
            while self.sights and now-self.sights[0].capture > SAMPLE_WINDOW:
                self.sights.popleft()
        try:
            offline = not base.get("online")
            if offline != self.stationary:
                self.invalidate("底盘已断流" if offline else "底盘已恢复")
                self.base_history.clear()
                self.epoch = self.pose = None
                self.stationary = offline
            if not offline and self.base_pose(base, now) and (self.heights or self.pending):
                raise ValueError("底盘里程参考已改变")
            if self.heights is None or offline:
                self.check_stopped(base)
            if self.landmark_gap and now-self.point_stamp > SAMPLE_WINDOW:
                raise ValueError("肩踝观测中断超过 2 秒")
            sight = self.observe(camera_sample, obs, layout, tray, now, after,
                                 feet=True, stationary=offline)
            if now-sight.capture > FRAME_AGE:
                # Re-polling a cached result is not evidence for a new aim or motion.
                self.aim = None
                if not self.landmark_gap:
                    self.problem = ""
                return
            if self.heights is not None:
                self.locate(sight)
            self.problem = ""
        except ValueError as exc:
            if (isinstance(exc, MissingLandmarks) and self.run_id is None
                    and (self.heights is None or now-self.point_stamp <= SAMPLE_WINDOW)
                    and not base.get("direction") and not base.get("zero_pending")
                    and (offline or base.get("requested_wheels")==[0,0])):
                # Clear every actionable output. Only a new complete exposure
                # at the same location may recover a stationary calibration.
                self.landmark_gap = self.heights is not None
                self.aim = self.estimate = self.bearing = None
                self.problem = str(exc)
            elif isinstance(exc, WaitingExposure) and self.pending and not self.sights:
                self.problem = str(exc)
            else:
                self.invalidate(str(exc))
            return
        self.try_calibration(base, now)

    def request_calibration(self, reference, goal, seq, base, now):
        if self.pending or self.heights is not None:
            raise ValueError("请先取消上次标定")
        self.check_stopped(base)
        self.check_reference(reference)
        self.set_goal(goal)
        self.pending = (now+CALIBRATION_TIMEOUT, reference, seq)
        self.note = ""
        self.try_calibration(base, now)

    def try_calibration(self, base, now):
        if not self.pending or self.problem or len(self.sights)!=3 or self.awaiting_frame(now):
            return
        _, reference, seq = self.pending
        try:
            self._calibrate(reference, self.goal, seq, base, now)
        except ValueError as exc:
            self.problem = str(exc)
        else:
            self.pending = None

    def lock(self, reference, goal, seq, base, now):
        if self.stationary or not base.get("online"):
            raise ValueError("底盘离线，仅支持静止预览")
        self._calibrate(reference, goal, seq, base, now)

    def _calibrate(self, reference, goal, seq, base, now):
        if self.heights is not None:
            raise ValueError("请先解除上次标定")
        self.check_reference(reference)
        self.check_stopped(base)
        if self.problem or len(self.sights) != 3 or now-self.sights[0].capture > SAMPLE_WINDOW:
            raise ValueError(self.problem or "等待同一站立者的三次新曝光")
        if not self.stationary and any(math.dist(s.axle, self.pose[:2]) > .015 for s in self.sights):
            raise ValueError("车和人须在标定期间站定")
        ankles = [s.at_radius(reference, s.foot) for s in self.sights]
        shoulders = [s.at_radius(reference) for s in self.sights]
        for points, tolerance in ((ankles, .045), (shoulders, .09)):
            if (max(p[2] for p in points)-min(p[2] for p in points) > tolerance or
                    any(math.dist(p[:2], points[-1][:2]) > .12 for p in points)):
                raise ValueError("人体站位或关键点不稳定，请稍候再标定")
        heights = median(p[2] for p in ankles), median(p[2] for p in shoulders)
        if not .55 <= heights[1]-heights[0] <= 1.9:
            raise ValueError("肩踝标定高度异常，请核对实测距离和站姿")
        self.set_goal(goal)
        self.heights = heights
        self.lock_id = None if self.stationary else seq
        self.reference_m = float(reference)
        try:
            self.locate(self.sights[-1])
        except ValueError as exc:
            self.invalidate(str(exc))
            raise
        self.note = ""
        if self.awaiting_frame(now):
            self.aim = None

    def locate(self, sight):
        foot_z, shoulder_z = self.heights
        upper, lower = sight.ray[2], sight.foot[2]
        # For an upright subject both landmarks share horizontal range r.
        # Subtract z = lens_z + r*slope to cancel the lens height. Individual
        # rays can cross horizontal; only the separation must be resolvable.
        span = upper-lower
        if not finite(span) or span < MIN_BODY_SLOPE_SPAN:
            raise ValueError("肩踝间距太小，请站直并让全身入镜")
        distance = (shoulder_z-foot_z)/span
        if not .55 <= distance <= 6.:
            raise ValueError("人体超出可信测距范围")
        shoulder = sight.at(distance)
        ankle = sight.at(distance, sight.foot)
        mismatch = (abs(shoulder[2]-shoulder_z) > ANKLE_HEIGHT_TOLERANCE or
                    abs(ankle[2]-foot_z) > ANKLE_HEIGHT_TOLERANCE or
                    math.dist(ankle[:2], shoulder[:2]) > MAX_LATERAL_GAP)
        drop = sight.origin[2] - foot_z
        check_point = None
        if upper > MIN_SHOULDER_SLOPE:
            shoulder_range = (shoulder_z-sight.origin[2])/upper
            check_point = sight.at(shoulder_range)[:2]
            mismatch |= not .55 <= shoulder_range <= 6. or abs(shoulder_range-distance) > .20
            if drop >= max(MIN_DROP_FOR_RELATIVE_CHECK, .03*shoulder_range):
                # Preserve the former checks where informative, in forward
                # projection. Never divide by the ankle slope, even at zero.
                residual = abs(drop+lower*shoulder_range)
                mismatch |= (residual > min(ANKLE_HEIGHT_TOLERANCE, ANKLE_DROP_FRACTION*drop,
                                            MAX_RANGE_GAP*abs(lower)) or
                             not -.55*lower <= drop <= -6.*lower)
        if mismatch:
            if self.point is not None and math.dist(shoulder[:2], self.point) <= .12:
                raise MissingLandmarks("脚踝与肩部测距不一致，请站稳并保持全身入镜")
            raise ValueError("脚踝与肩部测距不一致，请核对站姿、地面和遮挡")
        point = shoulder[:2]
        if self.point is not None:
            dt = sight.capture-self.point_stamp
            gap = math.dist(point, self.point)
            if self.landmark_gap:
                if dt <= 0 or dt > SAMPLE_WINDOW or gap > .12:
                    raise ValueError("遮挡后站位改变，请核对目标")
            elif dt > FRAME_AGE or gap > .16+1.2*dt:
                raise ValueError("人体位置跳变或观测不连续")
            # Reject ankle-only jitter after validation. Compare in the odometry
            # frame so a moving base still sees its distance to a still subject change.
            elif (check_point is not None and gap <= SPAN_JITTER_M
                  and math.dist(check_point, self.point) <= STILL_SHOULDER_M):
                point = self.point
                shoulder = (*point, shoulder_z)
        self.landmark_gap = False
        self.point, self.point_stamp = point, sight.capture
        self.aim = None if self.stationary else shoulder
        x, y, yaw = (0.,0.,0.) if self.stationary else self.pose
        bx, by = rotate(point[0]-x, point[1]-y, -yaw)
        self.estimate, self.bearing = math.hypot(bx, by), math.atan2(by, bx)

    def state(self):
        waiting = self.awaiting_frame(self.updated)
        ready = not self.stationary and not self.problem and len(self.sights)==3 and (
            self.lock_id is not None or self.updated-self.sights[0].capture <= SAMPLE_WINDOW)
        return dict(mode="follow", range_method="shoulder_span", ready=ready, waiting_frame=waiting, samples=len(self.sights),
                    calibrating=bool(self.pending), preview_only=self.stationary and self.heights is not None,
                    calibration_seconds=math.ceil(self.pending[0]-self.updated) if self.pending else None,
                    age_ms=round(1000*(self.updated-self.last_capture)) if self.sights else None,
                    lock_id=self.lock_id, run_id=self.run_id, goal_m=self.goal, reference_m=self.reference_m, speed=self.speed,
                    estimated_m=round(self.estimate, 2) if self.estimate is not None else None,
                    bearing_deg=round(math.degrees(self.bearing), 1) if self.bearing is not None else None,
                    motion=self.motion()[1], reason=self.problem, last_stop=self.note)
