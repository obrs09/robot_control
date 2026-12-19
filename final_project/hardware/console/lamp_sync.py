"""Convert the two-screw mount geometry into the lamp driver's command angles."""
import json
import math
import sys
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path

# The installer places the shared calculator alongside this module on the Pi.
source = Path(__file__).resolve().parents[1]/"roomba675_kinematics"
if (source/"camera_to_head.py").is_file():
    sys.path.append(str(source))
try:
    from camera_to_head import lamp_angles
except ImportError:
    lamp_angles = None

CONFIG = Path.home()/".config/lighting-console/lamp-sync.json"
MEASURED_HOME_ELEVATION = 30.  # Beam elevation at the tilt servo's mechanical middle pulse.
MAX_ELEVATION = 90.            # Measured upper stop, relative to the horizontal plane.
UP_TRAVEL = MAX_ELEVATION - MEASURED_HOME_ELEVATION
# Source workers publish at 10 Hz; a wedged worker must not keep driving the lamp.
MAX_SAMPLE_AGE = .5


def finite(value):
    try:
        return type(value) in (int,float) and math.isfinite(value)
    except OverflowError:
        return False


@dataclass(frozen=True)
class Alignment:
    tray_forward_mm: float = 0.
    pan_sign: int = 1
    tilt_sign: int = 1
    pan_zero_deg: float = 0.
    center_elevation_deg: float = MEASURED_HOME_ELEVATION

    @classmethod
    def load(cls, path=CONFIG):
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            if not isinstance(data, dict):
                raise ValueError("灯头标定必须是 JSON 对象")
            for key in ("pan_sign", "tilt_sign"):
                sign = data.get(key, 1)
                if type(sign) is not int or sign not in (-1, 1):
                    raise ValueError("灯头轴方向须为 1 或 −1")
            # The old example used 0 for an untrimmed mount. A measured nonzero
            # value was the absolute servo command for a horizontal beam.
            old_level = data.pop("tilt_zero_deg", 0)
            if not finite(old_level):
                raise ValueError("灯头水平指令必须是有限角度")
            if old_level:
                old_center = -data.get("tilt_sign", 1) * old_level
                if data.setdefault("center_elevation_deg", old_center) != old_center:
                    raise ValueError("灯头回中仰角与原水平指令标定不一致")
            cfg = cls(**data)
            if not finite(cfg.tray_forward_mm) or not -6 <= cfg.tray_forward_mm <= 6:
                raise ValueError("托盘前移量须在 −6 至 +6 mm 之间")
            if not finite(cfg.pan_zero_deg):
                raise ValueError("灯头水平轴零点必须是有限角度")
            if not finite(cfg.center_elevation_deg) or not -90 <= cfg.center_elevation_deg <= MAX_ELEVATION:
                raise ValueError("灯头回中仰角须在 −90° 至 90° 之间")
        except FileNotFoundError:
            cfg = cls()
        except (OSError,ValueError,TypeError) as exc:
            return None, "灯光同步标定无效："+str(exc)
        return cfg, "" if lamp_angles is not None else "缺少相机到灯头的安装模型"

    def beam_elevation(self, tilt_command):
        return self.center_elevation_deg + self.tilt_sign * tilt_command

    def tilt_limits(self, pulse_degrees):
        # A boresight correction may tighten the envelope. It cannot add travel
        # beyond the measured 60 degrees from the mechanical middle to the stop.
        travel_up = min(UP_TRAVEL, MAX_ELEVATION - self.center_elevation_deg)
        low, high = pulse_degrees
        if self.tilt_sign > 0:
            return [low, min(high, travel_up)]
        return [max(low, -travel_up), high]

    @lru_cache(maxsize=4)
    def angles(self, pan, pitch_down, height, distance_mm):
        yaw, pitch_up = lamp_angles(pan, -pitch_down, height, distance_mm, self.tray_forward_mm)
        return self.commands(yaw, pitch_up)

    def commands(self, yaw, pitch_up):
        return self.pan_zero_deg + self.pan_sign * yaw, self.tilt_sign * (pitch_up - self.center_elevation_deg)

    @staticmethod
    def within_limits(target, limits):
        for name, angle, (lo,hi) in zip(("水平","俯仰"), target, limits):
            if not lo <= angle <= hi:
                raise ValueError(f"灯头{name}目标 {angle:.1f}° 超出限位 {lo:g}° 至 {hi:g}°")
        return target

    @staticmethod
    def lift_height(lift_sample, now):
        stamp, lift = lift_sample
        if not 0 <= now-stamp <= MAX_SAMPLE_AGE or not lift.get("ready"):
            raise ValueError("推杆状态不可用或已过期")
        height = lift.get("mm")
        if not lift.get("height_referenced") or not finite(height) or not 0 <= height <= 200:
            raise ValueError("请在伸缩杆卡片核对高度，或选用平行同步")
        return height

    def target(self, camera_sample, lift_sample, limits, distance_mm, now):
        stamp, camera = camera_sample
        if not 0 <= now-stamp <= MAX_SAMPLE_AGE or not camera.get("ready"):
            raise ValueError("相机云台状态不可用或已过期")
        position = camera.get("position")
        if (camera.get("enabled") != [True, True] or not isinstance(position, (list, tuple))
                or len(position) != 2 or not all(finite(v) for v in position)):
            raise ValueError("请先将相机云台回中或调准两轴，建立当前指令角")
        height = self.lift_height(lift_sample, now) if distance_mm is not None else 0.
        return self.within_limits(self.angles(*position, height, distance_mm), limits)
