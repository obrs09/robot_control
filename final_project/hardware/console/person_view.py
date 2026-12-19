"""Exposure-aligned monocular body rays in the wheel-odometry frame (metres)."""
import math
from collections import deque
from dataclasses import dataclass

from lamp_sync import finite  # Locates the shared mount model in a source checkout.
try:
    from camera_to_head import HEAD_X_MM, HEAD_Y_MM, camera_ray
except ImportError:
    camera_ray = None

FRAME_AGE = .85
# A repeated result can bridge two detector updates for stationary setup only.
# It must never extend a wheel command or be counted as another exposure.
CACHED_FRAME_AGE = 1.40
POSE_SKEW = .15
# Difference of vertical slopes, not the inclination of either single ray.
MIN_BODY_SLOPE_SPAN = .12


class MissingLandmarks(ValueError):
    """A body is visible, but this exposure cannot contribute a range."""


class WaitingExposure(ValueError):
    """The detector has not delivered a usable exposure yet."""


class MissedPerson(WaitingExposure):
    """The detector processed a fresh frame but did not see a usable person."""


DEFAULT_PERSON_PERCENT = 45
DEFAULT_DETECTOR_PERCENT = 30
MIN_PERSON_PERCENT = 1


def primary_person(people, percent=DEFAULT_PERSON_PERCENT):
    if type(percent) is not int or not MIN_PERSON_PERCENT <= percent <= 100:
        return None
    return max((p for p in people or [] if isinstance(p,dict) and finite(p.get("score"))
                and percent/100 <= p["score"] <= 1), key=lambda p: p["score"], default=None)


def selected_person(obs):
    people = obs.get("people") or []
    if obs.get("selection")=="locked":
        if obs.get("track_state")!="tracking" or not obs.get("track_id"):
            return None
        people = [p for p in people if isinstance(p,dict) and p.get("selected") is True]
        if len(people)!=1:
            return None
    return primary_person(people,obs.get("person_percent",DEFAULT_PERSON_PERCENT))


def overlap(a, b):
    area = max(0, min(a[2],b[2])-max(a[0],b[0])) * max(0, min(a[3],b[3])-max(a[1],b[1]))
    return area / ((a[2]-a[0])*(a[3]-a[1]) + (b[2]-b[0])*(b[3]-b[1]) - area)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rotate(x, y, angle):
    c, s = math.cos(angle), math.sin(angle)
    return c*x - s*y, s*x + c*y


def follow_points(person, width, height):
    points = person.get("follow_points")
    x0, y0, x1, y1 = person["box"]
    if (isinstance(points, list) and len(points) == 2
            and all(isinstance(p, list) and len(p) == 2 and all(finite(v) for v in p)
                    and max(x0-4, 4) <= p[0] <= min(x1+4, width-4) and max(y0-4, 4) <= p[1] <= min(y1+4, height-4)
                    for p in points) and points[1][1]-points[0][1] >= .35*(y1-y0)):
        return points
    return None


def add_sample(history, stamp, pose):
    if not history or stamp > history[-1][0]:
        history.append((stamp, pose))


def exposure_pose(history, capture, yaw_index=None):
    if not history:
        raise WaitingExposure("等待曝光时刻的底盘和相机姿态")
    before = after = None
    for sample in reversed(history):
        if sample[0] <= capture:
            before = sample
            break
        after = sample
    if before and after and max(capture-before[0], after[0]-capture) <= POSE_SKEW:
        fraction = (capture-before[0]) / (after[0]-before[0])
        return tuple(a + fraction*(wrap(b-a) if i == yaw_index else b-a)
                     for i, (a, b) in enumerate(zip(before[1], after[1])))
    nearest = min((s for s in (before, after) if s), key=lambda s: abs(s[0]-capture))
    if abs(nearest[0]-capture) <= POSE_SKEW:
        return nearest[1]
    raise WaitingExposure("曝光与姿态时间不匹配")


@dataclass(frozen=True)
class Sight:
    capture: float
    axle: tuple
    origin: tuple
    ray: tuple  # Unit horizontal direction and vertical slope; z zero at the retracted lamp pivot.
    box_height: float
    foot: tuple | None = None
    box: tuple | None = None

    def at(self, distance, ray=None):
        return tuple(a + distance*b for a, b in zip(self.origin, ray or self.ray))

    def at_radius(self, radius, ray=None):
        ray = ray or self.ray
        dx, dy = self.origin[0]-self.axle[0], self.origin[1]-self.axle[1]
        along = dx*ray[0] + dy*ray[1]
        return self.at(math.sqrt(radius*radius-dx*dx-dy*dy+along*along)-along, ray)


class PersonView:
    def __init__(self):
        if camera_ray is None:
            raise ValueError("缺少相机安装几何文件")
        self.base_history = deque(maxlen=100)
        self.camera_history = deque(maxlen=40)
        self.sights = deque(maxlen=3)
        self.epoch = self.pose = self.aim = None
        self.last_capture = self.updated = -math.inf
        self.last_sequence = None
        self.missed_frame = None
        self.problem = "等待底盘与人体观测"

    def base_pose(self, base, now):
        stamp = base.get("odom_stamp")
        if not base.get("online") or not finite(stamp) or not 0 <= now-stamp <= .45:
            raise ValueError("底盘里程已过期")
        changed = self.epoch != base["odom_epoch"]
        if changed:
            self.base_history.clear()
            self.camera_history.clear()
            self.sights.clear()
            self.epoch = base["odom_epoch"]
        x, y = base["odom_mm"]
        self.pose = (x/1000, y/1000, math.radians(base["heading_deg"]))
        add_sample(self.base_history, stamp, self.pose)
        return changed

    def observe(self, camera_sample, obs, layout, tray, now, after, feet=False, stationary=False):
        camera_stamp, camera = camera_sample
        position = camera.get("position")
        if obs is None:
            self.camera_history.clear()
            raise ValueError("请在相机卡片选择人体并开启云台跟随")
        if (not layout or not camera.get("ready") or camera.get("enabled") != [True, True]
                or camera_stamp <= after or not 0 <= now-camera_stamp <= .45
                or not isinstance(position, (tuple, list)) or len(position) != 2
                or not all(finite(v) for v in position)):
            self.camera_history.clear()
            raise ValueError("请让相机两轴回中并开启人体云台跟随")
        add_sample(self.camera_history, camera_stamp, tuple(position))
        capture = obs.get("capture")
        if not finite(capture) or capture <= after or type(obs.get("sequence")) is not int:
            raise WaitingExposure("正在等人体识别的第一帧，请保持站定")
        repeat = bool(self.sights and capture == self.last_capture and obs["sequence"] == self.last_sequence)
        key = (capture, obs["sequence"])
        limit = CACHED_FRAME_AGE if feet and (repeat or key == self.missed_frame) else FRAME_AGE
        if not obs.get("fresh") or not 0 <= now-capture <= limit:
            raise WaitingExposure(f"人体观测已过期（{(now-capture)*1000:.0f} ms），等待新画面")
        if capture < self.last_capture:
            raise ValueError("人体曝光时间回退")
        if obs.get("target", "person") != "person":
            raise ValueError("请切换到人体跟随")
        if feet and obs.get("pose_available") is False:
            raise ValueError("人体姿态模型未就绪，无法测量脚踝和肩部")
        size = layout["tracking_calibration"]["size_px"]
        if [obs.get("width"), obs.get("height")] != size:
            raise ValueError("画面尺寸与相机标定不符")
        people = obs.get("people") or []
        person = selected_person(obs)
        if person is None:
            if obs.get("selection")=="locked":
                if obs.get("track_state")=="missing" and obs.get("people")==[]:
                    raise MissedPerson("等待锁定目标")
                raise WaitingExposure("请重新选人" if obs.get("track_state") in ("ambiguous","lost") else "等待锁定目标")
            if obs.get("people")==[]:
                raise MissedPerson("等待人体进入画面")
            cutoff = obs.get("person_percent",DEFAULT_PERSON_PERCENT)
            if (len(people)==1 and isinstance(people[0],dict) and finite(people[0].get("score"))
                    and type(cutoff) is int and MIN_PERSON_PERCENT <= cutoff <= 100
                    and 0 <= people[0]["score"] < cutoff/100):
                raise MissedPerson("人体置信度不足，请正对镜头")
            raise WaitingExposure("人体置信度不足，请正对镜头" if people else "等待人体进入画面")
        box = person.get("box")
        w, h = size
        if not isinstance(box, (list, tuple)) or len(box) != 4 or not all(finite(v) for v in box):
            raise ValueError("人体框无效")
        x0, y0, x1, y1 = box
        if not (0 <= x0 < x1 <= w and 0 <= y0 < y1 <= h):
            raise ValueError("人体框超出画面")
        if obs.get("selection")!="locked" and sum(isinstance(p,dict) and p.get("score")==person["score"] for p in people)>1:
            raise ValueError("最高分人体并列，等待明确的测距目标")
        if feet and self.sights and overlap(self.sights[-1].box, box) < .20:
            raise ValueError("最高分人体位置跳变，请核对目标")
        sequence = obs["sequence"]
        if repeat:
            if feet and follow_points(person, w, h) is None:
                raise ValueError("请让同一个人的双肩和双脚踝清晰入镜")
            return self.sights[-1]
        if capture <= self.last_capture or sequence == self.last_sequence:
            raise WaitingExposure("等待新的有效曝光")
        pan, pitch = exposure_pose(self.camera_history, capture)
        # Static previews use camera geometry in the local axle frame only.
        x, y, yaw = (0.,0.,0.) if stationary else exposure_pose(self.base_history, capture, yaw_index=2)
        fy = fx = abs(layout["tracking_calibration"]["matrix"][0][0])*180/math.pi
        if not finite(fx) or fx < 1:
            raise ValueError("缺少镜头水平方位标定")

        def project(px, py):
            origin, ray = camera_ray(pan, pitch, (px-w/2)/fx, (py-h/2)/fy, tray)
            ox, oy = rotate(*origin[:2], yaw)
            rx, ry = rotate(*ray[:2], yaw)
            horizontal = math.hypot(rx, ry)
            if horizontal < .15:
                raise ValueError("镜头过于接近竖直，无法确定人体方位")
            return (x+ox, y+oy, origin[2]), (rx/horizontal, ry/horizontal, ray[2]/horizontal)

        foot = None
        if feet:
            points = follow_points(person, w, h)
            if person.get("follow_points") is None or key == self.missed_frame:
                self.missed_frame = key
                raise MissingLandmarks("最高分人体的双肩或双脚踝不清晰，请全身入镜")
            if points is None:
                raise ValueError("最高分人体关键点超出有效范围，请全身入镜")
            origin, ray = project(*points[0])
            _, foot = project(*points[1])
            if ray[2]-foot[2] < MIN_BODY_SLOPE_SPAN:
                raise MissingLandmarks("肩踝间距太小，请站直并让全身入镜")
        else:
            anchor = person.get("pitch_anchor_y")
            if not finite(anchor) or not y0 <= anchor <= y1:
                anchor = y0+.4*(y1-y0)
            origin, ray = project((x0+x1)/2, anchor)
        self.last_capture, self.last_sequence = capture, sequence
        sight = Sight(capture, (x, y), origin, ray, (y1-y0)/h, foot, tuple(box))
        self.sights.append(sight)
        return sight

    @property
    def aim_until(self):
        return self.last_capture+FRAME_AGE

    def lamp_angles(self, mount, lift_sample, limits, now):
        if self.problem or self.aim is None or now-self.updated > .35 or now>=self.aim_until:
            raise ValueError(self.problem or "等待有效的人体观测")
        height = mount.lift_height(lift_sample, now)
        x, y, heading = self.pose
        bx, by = rotate(self.aim[0]-x, self.aim[1]-y, -heading)
        dx, dy = bx-HEAD_X_MM/1000, by-HEAD_Y_MM/1000
        yaw = math.degrees(math.atan2(dy, dx))
        pitch = math.degrees(math.atan2(self.aim[2]-height/1000, math.hypot(dx, dy)))
        return mount.within_limits(mount.commands(yaw, pitch), limits)
