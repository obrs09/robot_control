"""One measured obstacle on a fixed orbit. No sensor is interpreted as a range."""
from dataclasses import dataclass
import math

from lamp_sync import finite

MIN_RADIUS, MAX_RADIUS = 1.5, 3.5
# Distances in metres. The chassis must fit an 18 cm disk around the axle.
MAX_ERROR = .05
CLEARANCE = .18 + MAX_ERROR + .07
MAX_SLOPE = .38
FINAL_RUN = .20
MAX_SPEED = 50  # mm/s per wheel, including pivots
TIGHT_ERROR = .03
TIGHT_CLEARANCE = .18 + TIGHT_ERROR + .05
EXIT_SLOPE = math.tan(math.radians(25))
EXIT_LEAD = .12
TIGHT_FINAL = .16


def cm(value):
    return round(100 * value, 1)


@dataclass(frozen=True)
class Plan:
    radius: float
    direction: str
    length: float
    near: float
    far: float
    half_width: float
    offset: float
    ramp: float
    pad: float
    compact: bool = False

    @property
    def start(self):
        if self.compact:
            # Never drive a few centimetres towards a nearby obstacle just to turn.
            return max(0., self.near - self.pad - .12)
        return self.near - self.pad - self.ramp

    @property
    def rejoin(self):
        if self.compact:
            return self.far + EXIT_LEAD + self.ramp
        return self.far + self.pad + self.ramp

    def obstacle_distance(self, s, r):
        """Exact axle distance to the nearest point in the measured polar sector."""
        gap = max(self.near - s, s - self.far, 0.) / self.radius
        along = r * math.cos(gap)
        corner = min(self.radius + self.half_width, max(self.radius - self.half_width, along))
        return math.hypot(r * math.sin(gap), along - corner)

    def profile(self, s):
        """Return radius, dr/ds and phase. s is the original arc, not wheel travel."""
        if self.compact:
            if s < self.start:
                return self.radius, 0., "沿原弧"
            if s < self.far + EXIT_LEAD:
                return self.radius + self.offset, 0., "沿内弧绕过"
            if s < self.rejoin:
                # A logarithmic spiral keeps the subject at a constant bearing.
                r = self.radius * math.exp(EXIT_SLOPE * (s-self.rejoin) / self.radius)
                return r, EXIT_SLOPE * r / self.radius, "斜向并回原弧"
            return self.radius, 0., "回到原弧"
        if s <= self.start:
            return self.radius, 0., "沿原弧"
        if s >= self.rejoin:
            return self.radius, 0., "回到原弧"
        if self.near - self.pad <= s <= self.far + self.pad:
            return self.radius + self.offset, 0., "绕过障碍"
        leaving = s < self.near - self.pad
        angle = math.pi * (s - self.start if leaving else self.rejoin - s) / self.ramp
        slope = .5 * math.pi * self.offset * math.sin(angle) / self.ramp
        return (self.radius + .5 * self.offset * (1 - math.cos(angle)),
                slope if leaving else -slope, "驶离原弧" if leaving else "并回原弧")

    def describe(self):
        return dict(direction=self.direction, side="外侧" if self.offset > 0 else "内侧",
                    length_cm=cm(self.length), near_cm=cm(self.near), far_cm=cm(self.far),
                    half_width_cm=cm(self.half_width), offset_cm=cm(self.offset),
                    start_cm=cm(self.start), rejoin_cm=cm(self.rejoin), compact=self.compact,
                    speed_limit=40 if self.compact else MAX_SPEED)


def plan_detour(radius, spec):
    if not finite(radius) or not MIN_RADIUS <= radius <= MAX_RADIUS:
        raise ValueError("实测半径须在 1.5 至 3.5 m 之间")
    if not isinstance(spec, dict) or spec.get("direction") not in ("ccw", "cw"):
        raise ValueError("请选择绕行的圆弧方向")

    def metres(name, label, allow_zero=False):
        value = spec.get(name)
        if not finite(value) or not (0 if allow_zero else 1) <= value <= 1200:
            raise ValueError(f"请核对{label}（厘米）")
        return value / 100

    length = metres("length_cm", "原弧总长")
    near = metres("near_cm", "障碍起点")
    far = near + metres("depth_cm", "障碍长度")
    width = metres("half_width_cm", "障碍横向占用")
    outer = metres("outer_clear_cm", "外侧净空", True)
    inner = metres("inner_clear_cm", "内侧净空", True)
    if length > math.pi * radius or not near < far < length:
        raise ValueError("障碍须在起点和原终点之间，路线最多半圈")
    if width > .25:
        raise ValueError("障碍离原弧最远超过 25 cm，超出单障碍绕行范围")

    compact = spec.get("compact", False)
    if type(compact) is not bool:
        raise ValueError("请选择有效的绕行方式")
    if compact:
        # Enter radially, facing the subject. A radial exit would put the
        # subject behind the camera, so leave on a forward-only spiral.
        pad = radius * math.asin(TIGHT_CLEARANCE / (radius - width))
        shift = width + TIGHT_CLEARANCE
        if radius - shift < MIN_RADIUS:
            raise ValueError("内绕会离人过近，请增大实测半径")
        ramp = radius * math.log(radius / (radius - shift)) / EXIT_SLOPE
        p = Plan(radius, spec["direction"], length, near, far, width, -shift, ramp, pad, True)
        reasons = []
        if near < pad:
            reasons.append(f"轮轴到障碍近边至少 {math.ceil(100*pad)} cm")
        if length < p.rejoin + TIGHT_FINAL:
            reasons.append(f"障碍远边到原终点至少 {math.ceil(100*(ramp+EXIT_LEAD+TIGHT_FINAL))} cm")
        if inner < shift + TIGHT_CLEARANCE:
            reasons.append(f"靠人一侧需 {math.ceil(100*(shift+TIGHT_CLEARANCE))} cm 净空")
        if reasons:
            raise ValueError("紧凑内绕条件不足。" + "。".join(reasons))
        return p

    # Inflate the polar sector by a disk. Outside this angular pad even the
    # innermost corner is CLEARANCE away from the ray through the axle.
    pad = radius * math.asin(CLEARANCE / (radius - width))
    if near < pad or length - far < pad:
        raise ValueError(f"起点或原终点离障碍太近，前后至少各留 {math.ceil(100*pad)} cm，另需转向和并回空间")
    candidates = []
    failures = []
    for sign, room, side in ((1, outer, "外侧"), (-1, inner, "内侧")):
        offset = sign * (width + CLEARANCE)
        if not MIN_RADIUS <= radius + offset <= MAX_RADIUS:
            failures.append(f"{side}超出半径范围")
            continue
        # Bound heading relative to the tangent: tan(delta) = R/r * dr/ds.
        ramp = .5 * math.pi * abs(offset) / MAX_SLOPE * max(1., radius / (radius + offset))
        plan = Plan(radius, spec["direction"], length, near, far, width, offset, ramp, pad)
        if plan.start < 0 or plan.rejoin + FINAL_RUN > length:
            before = math.ceil(100 * (pad + ramp))
            after = math.ceil(100 * (pad + ramp + FINAL_RUN))
            failures.append(f"{side}需障碍前至少 {before} cm、后至少 {after} cm 再到原终点")
        elif room < abs(offset) + CLEARANCE:
            failures.append(f"{side}需距原弧至少 {math.ceil(100*(abs(offset)+CLEARANCE))} cm 净空")
        else:
            candidates.append((room, plan))
    if not candidates:
        raise ValueError("无法绕行。" + "。".join(failures))
    return max(candidates, key=lambda pair: pair[0])[1]


class Detour:
    """Progress survives button release, never a new lock or odometry epoch."""
    def __init__(self, plan):
        self.plan = plan
        self.s = self.high = 0.
        self.phase = "沿原弧"
        self.target = plan.radius
        self.slope = 0.
        self.rejoined = self.braking = self.finished = False
        self.still_since = self.still_counts = None
        self.failure = ""
        self.stage = "radial" if plan.compact and not plan.start else "approach"
        self.next_stage = None
        self.pause_stamp = None
        self.last_radius = plan.radius

    def fail(self, reason):
        self.failure = reason
        self.finished = False
        raise ValueError(reason)

    def stopped(self, base):
        stamp, counts = base.get("odom_stamp"), base.get("encoders")
        if (base.get("requested_wheels") != [0, 0] or base.get("direction")
                or base.get("zero_pending") or not finite(stamp)
                or not isinstance(counts, (list, tuple)) or len(counts) != 2):
            self.still_since = self.still_counts = None
            return False
        if tuple(counts) != self.still_counts:
            self.still_since, self.still_counts = stamp, tuple(counts)
        return stamp - self.still_since >= .25

    def compact_target(self, distance, base):
        p = self.plan
        # Monitor the actual swept disk even during radial motion, where
        # there is no single-valued radius as a function of arc progress.
        if p.obstacle_distance(self.s, distance) < TIGHT_CLEARANCE - TIGHT_ERROR:
            self.fail("车身离已标记障碍过近，请停车核对")
        inner = p.radius + p.offset
        if (not inner-TIGHT_ERROR <= distance <= p.radius+TIGHT_ERROR or
                abs(distance-self.last_radius) > .05):
            self.fail("内绕半径越界或里程跳变，请停车核对")
        self.last_radius = distance
        if self.next_stage:
            if base["odom_stamp"] - self.pause_stamp > 1.5:
                self.fail("转向前未确认停稳，请停车核对")
            if self.stopped(base):
                self.stage, self.next_stage = self.next_stage, None
                self.still_since = self.still_counts = None
        change = None
        if self.stage == "approach":
            target, slope, phase = p.radius, 0., "沿原弧"
            if self.s >= p.start - .005:
                change = "radial"
        elif self.stage == "radial":
            if abs(self.s - p.start) > TIGHT_ERROR:
                self.fail("向内移车时偏离转向点，请停车核对")
            target, slope, phase = inner, 0., "朝圆心短移"
            if distance <= inner + .006:
                change = "pass"
        elif self.stage == "pass":
            target, slope, phase = inner, 0., "沿内弧绕过"
            if self.s >= p.far + EXIT_LEAD:
                change = "exit"
        elif self.stage == "exit":
            target, slope, phase = p.profile(max(p.far+EXIT_LEAD, self.s))
            if self.s >= p.rejoin:
                change = "final"
        else:
            target, slope, phase = p.radius, 0., "回到原弧"
        if self.stage != "radial" and abs(distance-target) > TIGHT_ERROR:
            self.fail("偏离紧凑路线超过 3 cm，请停车重新量距")
        if change and not self.next_stage:
            self.next_stage, self.pause_stamp = change, base["odom_stamp"]
        self.target, self.slope = target, slope
        self.phase = "停车确认后转向" if self.next_stage else phase

    def update(self, sweep, distance, bearing, base):
        if self.failure:
            raise ValueError(self.failure)
        p = self.plan
        sign = 1 if p.direction == "ccw" else -1
        progress = sign * math.radians(sweep) * p.radius
        if not all(map(math.isfinite, (progress, distance, bearing))):
            self.fail("绕行里程无效，请停车重新量距")
        if progress < self.high - .02 or progress > self.s + .05:
            self.fail("绕行里程回退或跳变，请停车重新量距")
        self.s, self.high = progress, max(self.high, progress)
        if p.compact:
            self.compact_target(distance, base)
            if self.stage != "final":
                return
        else:
            self.target, self.slope, self.phase = p.profile(progress)
            if abs(distance - self.target) > MAX_ERROR:
                self.fail("偏离绕行路线超过 5 cm，请停车重新量距")
        on_arc = abs(distance - p.radius) <= .03 and abs(sign*bearing - math.pi/2) <= math.radians(8)
        if progress >= p.rejoin:
            if on_arc and progress <= p.length - .10:
                self.rejoined = True
            if not self.rejoined:
                self.phase = "核对并回位置"
                if progress > p.length - .10:
                    self.fail("未能在终点前并回原弧，已请求停车")
        if progress > p.length + .02:
            self.fail("已超出原弧终点，请停车核对")
        if self.braking:
            if not on_arc or abs(progress - p.length) > .025:
                self.fail("停车位置偏离终点，请核对")
            # A zero OI request alone does not demonstrate that the wheels
            # stopped. Count only distinct odometry samples after the stop.
            self.finished = self.stopped(base)

    def steering(self, direction, distance, bearing, speed):
        p = self.plan
        if self.failure:
            raise ValueError(self.failure)
        if self.braking:
            raise ValueError("已到原弧终点，请解锁后再设置路线")
        if direction != p.direction:
            raise ValueError("绕行只能按已锁定的方向行驶")
        if self.next_stage:
            return self.target, 0
        remaining = p.length - self.s
        if remaining <= .012:
            sign = 1 if direction == "ccw" else -1
            if (not self.rejoined or abs(distance - p.radius) > .03 or
                    abs(sign*bearing - math.pi/2) > math.radians(8)):
                self.fail("终点位置或朝向超差，已请求停车")
            self.braking = True
            raise ValueError("已到原弧终点附近，等待停车确认")
        speed = min(speed, MAX_SPEED, max(25, round(remaining * 650)))
        if p.compact:
            speed = min(speed, 40)
            if self.stage == "radial" and distance - self.target < .08:
                speed = min(speed, 25)
        # The shared polar controller uses atan(.45*(target-r)/v). Supply
        # the desired tangent's feedforward term in addition to radial feedback.
        target = self.target + self.slope * p.radius / distance * (speed / 1000) / .45
        return target, speed

    def state(self):
        phase = ("路线失效" if self.failure else "终点停车已确认" if self.finished else
                 "终点停车中" if self.braking else self.phase)
        return dict(**self.plan.describe(), phase=phase, progress_cm=cm(self.s),
                    target_cm=cm(self.target), rejoined=self.rejoined, finished=self.finished,
                    blocked=bool(self.failure or self.braking), failure=self.failure)
