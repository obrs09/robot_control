"""Local motor outputs and measured gimbal geometry. Calls are serialized by the controller."""
import fcntl
import json
import math
import os
import time
from pathlib import Path

import lgpio
from lamp_sync import Alignment, UP_TRAVEL
from person_view import selected_person
try:
    import numpy as np
    from gimbal_runtime import CHANNELS, DIRECTORY, RANGE_FILE, ImageCentering, Waveshare
except ImportError:
    CHANNELS = (1, 0)
    DIRECTORY = RANGE_FILE = ImageCentering = Waveshare = None

RUNTIME = Path(os.environ.get("XDG_RUNTIME_DIR", "/run/user/%d" % os.getuid()))
LAMP_RANGE = Path.home()/".config/lighting-console/lamp-range.json"
PWM_PIN, DIR_PIN = 23, 24  # MD13S PWM and DIR, BCM numbering
STROKE, RATE = 200., 14.


def numeric(value, low, high):
    if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"数值必须在 {low:g} 到 {high:g} 之间")
    return float(value)


class ParkedAngles:
    """Last issued angles after release, for choosing targets on the next boot."""
    def __init__(self, name, geometry, limits):
        directory = Path(os.environ.get("XDG_STATE_HOME") or Path.home()/".local/state")
        self.path = directory/"lighting-console"/(name+"-parked.json")
        self.geometry = geometry
        self.angles = [None, None]
        self.commanded = set()
        try:
            record = json.loads(self.path.read_text())
            if record["geometry"] == geometry and len(record["angles"]) == 2:
                for axis, value in enumerate(record["angles"]):
                    if type(value) in (int, float) and limits[axis][0] <= value <= limits[axis][1]:
                        self.angles[axis] = float(value)
        except (OSError, ValueError, KeyError, TypeError):
            pass

    def save(self, positions):
        angles = self.angles.copy()
        for axis in self.commanded:
            angles[axis] = positions[axis]
        self.commanded.clear()
        if angles == self.angles:
            return
        self.angles = angles
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
            temp = self.path.with_suffix(".tmp")
            temp.write_text(json.dumps({"geometry": self.geometry, "angles": angles}, allow_nan=False))
            temp.replace(self.path)
        except (OSError, ValueError, TypeError):
            pass  # The optional display hint cannot invalidate a verified stop.


class Lift:
    def __init__(self):
        self.gpio = None
        self.position = self.target = None
        self.checked = False
        self.height_referenced = False
        self.reference_reason = "请核对推杆实际高度"
        self.sign, self.deadline, self.since, self.last_stop = 0, 0., time.monotonic(), 0.
        self.last_sign = 0
        self.limit_latched = False
        self.cache = RUNTIME / "lighting-console-lift.json"
        self.error = ""
        try:
            self.gpio = lgpio.gpiochip_open(0)
            lgpio.group_claim_output(self.gpio, [PWM_PIN, DIR_PIN], [0, 0])
        except Exception as e:
            self.error = str(e)
            if self.gpio is not None:
                lgpio.gpiochip_close(self.gpio)
            self.gpio = None
        try:
            record = json.loads(self.cache.read_text())
            if not record["moving"] and record["mm"] is not None:
                self.position = numeric(record["mm"], 0, STROKE)
        except (OSError, ValueError, KeyError, TypeError):
            pass

    def _save(self):
        temp = self.cache.with_suffix(".tmp")
        temp.write_text(json.dumps({"moving": bool(self.sign), "mm": self.position}))
        temp.replace(self.cache)

    def _integrate(self, now):
        if self.sign and self.position is not None:
            self.position = min(STROKE, max(0., self.position + self.sign*RATE*(now-self.since)))
        self.since = now

    def stop(self, *, latch=False):
        self.target = None
        self.limit_latched = latch
        if self.gpio is not None:
            try:
                lgpio.group_write(self.gpio, PWM_PIN, 0)
                if lgpio.gpio_read(self.gpio, PWM_PIN) != 0:
                    raise OSError("推杆 PWM 未读回低电平")
            except Exception:
                if self.sign:
                    self.position = None
                self.height_referenced = False
                self.checked = False
                self.reference_reason = "停止读回异常，请重新核对高度"
                raise
        if self.sign:
            self._integrate(time.monotonic())
            self.last_sign, self.sign = self.sign, 0
            self.last_stop = time.monotonic()
            self._save()

    def zero(self):
        self.reference(0.)

    def reference(self, mm):
        if self.gpio is None or self.sign:
            raise ValueError("请先停稳推杆，再核对高度")
        self.position = None if mm is None else numeric(mm, 0, STROKE)
        self.checked = self.position is not None
        self.height_referenced = self.checked
        self.reference_reason = "" if self.checked else "动力或位置异常，请核对实际高度"
        self._save()

    def jog(self, sign, target=None):
        if self.gpio is None:
            raise ValueError("推杆输出不可用：" + self.error)
        if sign not in (-1, 1):
            raise ValueError("推杆方向无效")
        now = time.monotonic()
        self.tick(now)  # A delayed renewal cannot erase an already expired deadline.
        if self.limit_latched:
            raise ValueError("推杆已因超时停止，请松开后再操作")
        if self.sign != sign:
            if self.sign:
                self.stop()
            if self.last_sign == -sign and now-self.last_stop < .10:
                raise ValueError("推杆换向中，请稍后再按")
            # Manual jogging can still reach the physical end switch when the time estimate drifts.
            self.sign, self.since = sign, now
            self.checked = False
            self.reference_reason = "高度为通电时间估算，下次自动到位前请核对"
            try:
                self._save()  # Interrupted motion invalidates the persisted estimate.
                lgpio.group_write(self.gpio, PWM_PIN, 0 if sign > 0 else 2)
                lgpio.group_write(self.gpio, PWM_PIN, 1 if sign > 0 else 3)
            except Exception:
                self.height_referenced = False
                self.stop()
                raise
            self.began = now
        self.target = target
        self.deadline = now+.55 if target is None else now+abs(target-self.position)/RATE

    def go(self, value):
        value = numeric(value, 0, STROKE)
        if not self.checked:
            raise ValueError(self.reference_reason)
        self.stop()
        if abs(value-self.position) > .5:
            self.jog(1 if value>self.position else -1, value)

    def tick(self, now):
        self._integrate(now)
        if self.sign and now-self.began >= STROKE/RATE+1.5:
            self.position = None
            self.height_referenced = False
            self.reference_reason = "达到连续运行上限，请核对实际高度"
            self.stop(latch=True)
        elif self.sign and now >= self.deadline:
            self.stop(latch=self.target is None)

    def state(self):
        return dict(ready=self.gpio is not None, error=self.error, direction=self.sign,
                    mm=None if self.position is None else round(self.position,1), target=self.target,
                    travel=STROKE, rate=RATE, can_target=self.checked, height_referenced=self.height_referenced,
                    reference_reason=self.reference_reason)

    def close(self):
        self.stop()
        if self.gpio is not None:
            lgpio.gpiochip_close(self.gpio)


def pwm_channels():
    for chip in Path("/sys/class/pwm").glob("pwmchip*"):
        if "fe20c000.pwm" in str(chip.resolve()):
            return [chip/"pwm0",chip/"pwm1"]
    return []


class LightHead:
    def __init__(self, alignment=Alignment()):
        self.alignment = alignment
        self.pulse_degrees = [[-135.,135.],[-90.,90.]]
        self.paths = pwm_channels()
        self.enabled = [False, False]
        self.known = [False, False]
        self.pos, self.goal = [0.,0.], [0.,0.]
        self.error = ""
        self.pulses = [[500,1500,2500], [500,1500,2500]]
        self.range_error = ""
        self.range_source = "nominal"
        try:
            data = json.loads(LAMP_RANGE.read_text())
            bounds, pulses = [], []
            for i, name in enumerate(("pan", "tilt")):
                lo, hi = data[name]["degrees"]
                a, mid, b = data[name]["pulse_us"]
                for value in (a, mid, b): numeric(value, 500, 2500)
                numeric(lo, self.pulse_degrees[i][0], 0)
                numeric(hi, 0, self.pulse_degrees[i][1])
                if not lo < 0 < hi or not (a < mid < b or b < mid < a):
                    raise ValueError("云台角度和脉宽必须按轴单调标定")
                bounds.append([lo,hi])
                pulses.append([a,mid,b])
            self.pulse_degrees, self.pulses = bounds, pulses
            self.range_source = "configured"
        except FileNotFoundError:
            pass
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self.range_error = "顶部云台标定无效：" + str(exc)
            self.range_source = "invalid"
        low, high = self.pulse_degrees[1]
        # With unreadable calibration either command direction could be upward.
        tilt = alignment.tilt_limits((low, high)) if alignment else [max(low, -UP_TRAVEL), min(high, UP_TRAVEL)]
        self.limits = [self.pulse_degrees[0], tilt]
        self.parked = ParkedAngles("lamp", [self.pulse_degrees, self.pulses], self.limits)

    def reference(self, axis, value):
        if self.enabled[axis]:
            raise ValueError("请先释放舵机，再核对该轴当前角度")
        self.pos[axis] = self.goal[axis] = numeric(value, *self.limits[axis])
        self.known[axis] = True

    def center(self):
        self.aim((0., 0.))

    def set(self, axis, value):
        value = numeric(value, *self.limits[axis])
        if not self.ready():
            raise ValueError(self.range_error or "顶部云台的 GPIO12/13 PWM 尚未就绪")
        self._set(axis,value)

    def aim(self, target):
        pan, tilt = target
        values = [numeric(v,*limits) for v,limits in zip((pan,tilt),self.limits)]
        if not self.ready():
            raise ValueError(self.range_error or "顶部云台的 GPIO12/13 PWM 尚未就绪")
        for axis,value in enumerate(values):
            self._set(axis,value)

    def _set(self, axis, value):
        if not self.enabled[axis]:
            first = self.pos[axis] if self.known[axis] else value
            self.write(axis, first)
            # An interrupted enable write may already have reached the driver.
            self.enabled[axis] = True
            try:
                (self.paths[axis]/"enable").write_text("1")
            except OSError:
                self.known[axis] = False
                raise
            self.pos[axis], self.known[axis] = first, True
            self.parked.commanded.add(axis)
        self.goal[axis] = value

    def write(self, axis, value):
        low, mid, high = self.pulses[axis]
        end = 0 if value < 0 else 1
        pulse_us = mid + ((low if end == 0 else high)-mid)*value/self.pulse_degrees[axis][end]
        try:
            (self.paths[axis]/"duty_cycle").write_text(str(round(pulse_us)*1000))
        except OSError:
            self.known[axis] = False
            raise

    def tick(self, dt):
        for i, enabled in enumerate(self.enabled):
            delta = self.goal[i]-self.pos[i]
            if enabled and abs(delta)>.001:
                next_pos = self.pos[i] + max(-65*dt,min(65*dt,delta))
                self.write(i,next_pos)
                self.pos[i] = next_pos

    def stop(self):
        self.goal = self.pos.copy()
        errors = []
        for i, path in enumerate(self.paths):
            enable = path/"enable"
            try:
                if not self.enabled[i]:
                    # A previous service may have left an exported channel enabled.
                    try:
                        if enable.read_text().strip() == "0":
                            continue
                    except FileNotFoundError:
                        continue
                self.enabled[i] = True
                enable.write_text("0")
                if enable.read_text().strip() != "0":
                    raise OSError("PWM 仍启用")
                self.enabled[i] = False
            except Exception as exc:
                self.known[i] = False
                errors.append(f"PWM{i} {exc}")
        self.error = "，".join(errors)
        if errors:
            raise OSError(self.error)
        self.parked.save([round(v,1) if known else None for v,known in zip(self.pos,self.known)])

    def state(self, probe=True):
        mount = self.alignment
        return dict(ready=self.ready() if probe else False,
                    enabled=self.enabled.copy(), position=[round(v,1) if known else None for v,known in zip(self.pos,self.known)],
                    target=[v if known else None for v,known in zip(self.goal,self.known)],
                    parked=self.parked.angles.copy(),
                    center_elevation_deg=mount.center_elevation_deg if mount else None,
                    max_elevation_deg=max(mount.beam_elevation(v) for v in self.limits[1]) if mount else None,
                    beam_elevation_deg=round(mount.beam_elevation(self.pos[1]), 1) if mount and self.known[1] else None,
                    limits=self.limits, range_source=self.range_source, error=self.range_error or self.error)

    def ready(self):
        if self.range_error: return False
        if not self.paths:
            self.paths = pwm_channels()
        return len(self.paths)==2 and all(os.access(p/"enable",os.W_OK) for p in self.paths)


class CameraHead:
    def __init__(self):
        self.board = self.lock_file = self.controller = None
        self.seq = None
        self.tracking, self.error, self.offset = "waiting", "", None
        self.track_reason = ""
        self.detected = False
        self.known = [False,False]
        self.manual_reference = [False,False]
        self.last_probe = -10.
        self.limits = [[0.,0.],[0.,0.]]
        self.available_axes = [False,False]
        self.pos = [0.,0.]
        self.configuration_error = ""
        try:
            if RANGE_FILE is None: raise ValueError("缺少云台运行模块")
            self.layout = json.loads(RANGE_FILE.read_text())
            self.raw_pitch, self.optical = np.asarray(self.layout["tilt_pitch_map"], dtype=float).T
            bounds = np.asarray([self.layout["usable_pan_relative_deg"],self.layout["usable_pitch_relative_deg"]],dtype=float)
            center = np.asarray([self.layout["pan_zero_deg"],self.layout["tilt_center_down_deg"]],dtype=float)
            maximum = np.asarray(self.layout["limits"],dtype=float)
            tracking = self.layout["tracking_calibration"]
            matrix = np.asarray(tracking["matrix"],dtype=float)
            dims = tracking["size_px"]
            if (bounds.shape != (2,2) or maximum.shape != (2,) or center.shape != (2,)
                    or not np.isfinite(bounds).all() or not np.all(bounds[:,0]<bounds[:,1])
                    or not np.all((center>=0)&(center<=maximum)) or not np.all((maximum>0)&(maximum<=180))
                    or len(self.raw_pitch)<2 or not np.all(np.diff(self.raw_pitch)>0) or not np.all(np.diff(self.optical)>0)
                    or not np.isfinite(self.optical).all() or not np.isfinite(self.raw_pitch).all()
                    or self.raw_pitch[0]<0 or self.raw_pitch[-1]>maximum[1]
                    or bounds[0,0]+center[0]<0 or bounds[0,1]+center[0]>maximum[0]
                    or bounds[1,0]<self.optical[0] or bounds[1,1]>self.optical[-1]
                    or matrix.shape!=(2,2) or not np.isfinite(matrix).all() or not np.linalg.cond(matrix)<100
                    or not isinstance(dims,list) or len(dims)!=2 or any(type(n) is not int or n<=0 for n in dims)):
                raise ValueError("轴范围或跟随矩阵无效")
            self.pos, self.limits = center, bounds.tolist()
            self.raw_bounds = np.array([bounds[0] + center[0], np.interp(bounds[1], self.optical, self.raw_pitch)])
            tilt_cap = 0. if self.layout.get("operator_tilt_hold") else min(
                maximum[1], numeric(self.layout.get("ribbon_tilt_max_deg", float(maximum[1])), 0, 180))
            if self.raw_bounds[1,0] < tilt_cap < self.raw_bounds[1,1]:
                pitch_cap = np.interp(tilt_cap, self.raw_pitch, self.optical)
                self.limits[1][1] = math.floor(pitch_cap*10)/10
            self.available_axes = [True, bool(tilt_cap > self.raw_bounds[1,0] and self.limits[1][1] > self.limits[1][0])]
        except (OSError, ValueError, TypeError, KeyError, ArithmeticError) as exc:
            self.configuration_error = "相机云台标定不可用：" + str(exc)
        self.goal = self.pos.copy()
        geometry = None if self.configuration_error else [
            self.layout["pan_zero_deg"], self.layout["tilt_pitch_map"], self.limits, self.available_axes]
        self.parked = ParkedAngles("camera", geometry, self.limits)

    def ready(self):
        if self.configuration_error: return False
        now = time.monotonic()
        if self.board is not None: return True
        if self.lock_file is not None: return False  # A failed release still owns the board.
        if now-self.last_probe >= 4:
            self.last_probe = now
            try:
                handle = lgpio.i2c_open(1,0x40)
                try: self.detected = lgpio.i2c_read_byte_data(handle,0) >= 0
                finally: lgpio.i2c_close(handle)
            except Exception:
                self.detected = False
        return self.detected

    def _open(self):
        if self.configuration_error: raise ValueError(self.configuration_error)
        if self.board is not None:
            return
        if self.lock_file is not None:
            raise OSError("相机云台正在确认停止")
        lock_file = (DIRECTORY/"waveshare-camera.lock").open("a")
        try:
            fcntl.flock(lock_file,fcntl.LOCK_EX|fcntl.LOCK_NB)
            board = Waveshare(self.layout["limits"])
        except Exception:
            lock_file.close()
            raise
        self.lock_file, self.board = lock_file, board
        try:
            board.enabled[:] = False
            for i in range(2):
                if self.manual_reference[i]:
                    board.position[i] = self.pos[i]
                else:
                    self.known[i] = bool(board.known[i])
                    if self.known[i]: self.pos[i] = self.goal[i] = board.position[i]
            self.controller = ImageCentering(self.layout["tracking_calibration"]["matrix"], self.pos, self.raw_bounds)
            self.error = ""
        except Exception:
            self.stop()
            raise

    def _require_axes(self, targets):
        """Check every starting position and target before enabling any selected axis."""
        self._open()
        lower, upper = self.controller.effective_limits(self.board)
        for axis, target in targets.items():
            low, high = lower[axis], upper[axis]
            if not self.available_axes[axis] or high <= low or (self.known[axis] and not low <= self.pos[axis] <= high):
                break
            if target is not None and not low <= target <= high:
                break
        else:
            if targets:
                return
        if not self.board.has_output:
            os.close(self.board.fd)
            self.board = self.controller = None
            self.lock_file.close()
            self.lock_file = None
        raise ValueError("所选轴的起点或目标超出装配限位")

    def _invalidate_enabled(self):
        for axis in np.flatnonzero(self.board.enabled):
            self.known[axis] = self.manual_reference[axis] = False
            self.board.known[axis] = False

    def _activate(self, targets):
        if all(self.board.enabled[i] for i in targets): return
        for axis, target in targets.items():
            if not self.known[axis]:
                self.board.position[axis] = target  # First pulse goes directly to the selected angle.
            self.board.enabled[axis] = True
            self.manual_reference[axis] = False
        try:
            self.board.enable()
        except Exception:
            self._invalidate_enabled()
            raise
        for axis in targets:
            self.pos[axis], self.known[axis] = self.board.position[axis], True
            self.parked.commanded.add(axis)

    def raw(self, axis, value):
        if self.configuration_error: raise ValueError(self.configuration_error)
        value = numeric(value, *self.limits[axis])
        return value+self.layout["pan_zero_deg"] if axis==0 else np.interp(value,self.optical,self.raw_pitch)

    def reference(self, axis, value):
        raw = self.raw(axis, value)
        if self.lock_file and (self.board is None or self.board.enabled[axis]):
            raise ValueError("请先释放舵机，再核对该轴当前角度")
        self.pos[axis] = self.goal[axis] = raw
        self.manual_reference[axis] = self.known[axis] = True
        if self.board is not None: self.board.position[axis] = raw

    def center(self):
        targets = {axis: self.raw(axis, 0) for axis in (0, 1)}
        self._require_axes(targets)
        self.board.phase = "CENTER"
        self._activate(targets)
        self.goal[:] = [targets[0], targets[1]]

    def set(self, axis, value):
        raw = self.raw(axis,value)
        self._require_axes({axis: raw})
        self.board.phase = "CENTER"
        self._activate({axis: raw})
        self.goal[axis] = raw

    def tick(self, dt):
        if self.board is not None and np.any(abs(self.goal-self.pos)>.001):
            next_pos = self.pos + np.clip(self.goal-self.pos,-55*dt,55*dt)
            try:
                self.board.move(next_pos)
            except Exception:
                self._invalidate_enabled()
                raise
            self.pos = next_pos

    def start_follow(self):
        self._open()
        axes = np.flatnonzero((self.board.limits > 0) & self.available_axes)
        self._require_axes(dict.fromkeys(axes))
        lower, upper = self.controller.effective_limits(self.board)
        for axis in axes:
            if not self.known[axis]:
                hint = self.parked.angles[axis]
                angle = min(max(0., self.limits[axis][0]), self.limits[axis][1]) if hint is None else hint
                self.board.position[axis] = self.pos[axis] = np.clip(self.raw(axis, angle), lower[axis], upper[axis])
        self.goal = self.pos.copy()
        self.board.phase = "TRACK"
        self.controller.reset_target()
        self.seq, self.tracking, self.offset = None, "waiting", None
        self.track_reason = "等待新的识别画面"

    def _follow_move(self, target):
        axes = np.flatnonzero((self.board.limits > 0) & self.available_axes & (target != self.board.position))
        lower, upper = self.controller.effective_limits(self.board)
        # With no shaft feedback, allow time for the full travel on a first command.
        initial_travel = max((upper[i]-lower[i] for i in axes if not self.known[i]), default=0.)
        self._activate({i: target[i] for i in axes})
        try:
            self.board.move(target)
        except Exception:
            self._invalidate_enabled()
            raise
        return initial_travel

    def wait_for_target(self, reason):
        if self.controller.last_capture is not None:
            self.controller.reset_target()
        self.tracking, self.offset, self.track_reason = "waiting", None, reason

    def track(self, state, full_body=False):
        if self.board is None: return
        capture, seq = state.get("capture"), state.get("sequence")
        if not state.get("fresh") or type(capture) not in (float,int) or type(seq) is not int:
            return self.wait_for_target("等待新的识别画面")
        age = time.monotonic()-capture
        frame = seq,capture
        # The 40 Hz motor worker polls a slower detector. Re-reading an accepted
        # frame cannot move the board, and is not a new observation of target loss.
        if frame == self.seq and 0 <= age < 1.5:
            if age > .95: self.track_reason = "等待下一帧识别结果"
            return
        if not 0 <= age <= .95:
            return self.wait_for_target("识别画面已过期")
        if self.seq and capture <= self.seq[1]: return
        dims = [state.get("width"), state.get("height")]
        if dims != self.layout["tracking_calibration"]["size_px"]:
            return self.wait_for_target("画面尺寸与云台标定不符")
        face = state.get("target","person") == "face"
        label = "人脸" if face else "人体"
        detections = state.get("faces" if face else "people",[])
        if face:
            faces = [obj for obj in detections if obj.get("score",0) >= .80]
            if len(faces)>1:
                return self.wait_for_target("检测到多个人脸，等待单一目标")
            person = faces[0] if faces else None
        else:
            person = selected_person(state)
        if person is None:
            if not face and state.get("selection")=="locked":
                return self.wait_for_target("请重新选人" if state.get("track_state") in ("ambiguous","lost") else "等待锁定目标")
            return self.wait_for_target(label+"置信度不足" if detections else "等待"+label+"进入画面")
        self.seq, self.track_reason = frame, ""
        available = (self.board.limits > 0) & self.available_axes
        x0,y0,x1,y1 = person["box"]
        w,h = dims
        landmark, source = person.get("pitch_anchor_y"), person.get("pitch_source","face" if face else "box")
        fraction = .5 if face else .4
        if full_body and not face:
            landmark, source = None, "body_box"
            fraction = .64 if y1 >= .97*h else .36 if y0 <= .03*h else .5
        c = self.controller
        if c.pitch_source != source:
            c.samples[1].clear()
            c.direction[1] = c.pending_direction[1] = 0
            c.pitch_source = source
        anchor = landmark if landmark is not None else y0+fraction*(y1-y0)
        error = np.array([(x0+x1-w)/2, anchor-h/2])
        valid = available & [not (x0<.02*w and x1>.98*w),
                                      landmark is not None or not (y0<.02*h and y1>.98*h)]
        self._activate({i: self.pos[i] for i in np.flatnonzero(valid) if self.known[i]})
        self.offset = error.round(1).tolist()
        self.tracking = c.update(self.board,{"capture":capture},error,valid,np.array(dims),move=self._follow_move)
        self.board.tracking_state = self.tracking
        self.pos = self.board.position.copy()
        self.goal = self.pos.copy()

    def angles(self, raw):
        return [round(float(raw[0]-self.layout["pan_zero_deg"]),1),
                round(float(np.interp(raw[1],self.raw_pitch,self.optical)),1)]

    def state(self, probe=True):
        positions = [None,None] if self.configuration_error else self.angles(self.pos)
        enabled = self.board.enabled.tolist() if self.board is not None else [self.lock_file is not None]*2
        return dict(ready=self.ready() if probe else self.detected, enabled=enabled,
                    position=[p if known else None for p,known in zip(positions,self.known)],
                    target=[None,None] if self.configuration_error else
                           [p if known else None for p,known in zip(self.angles(self.goal),self.known)],limits=self.limits,
                    parked=self.parked.angles.copy(), available_axes=self.available_axes.copy(),
                    tracking=self.tracking,track_reason=self.track_reason,offset=self.offset,error=self.configuration_error or self.error)

    def stop(self):
        self.tracking, self.offset = "waiting", None
        self.track_reason = ""
        self.goal = self.pos.copy()
        if self.lock_file is None:
            return
        verified = False
        if self.board is not None:
            try:
                self.board.release()  # Verifies both FULL_OFF bits and closes its fd, even on error.
            except Exception as exc:
                self.error = str(exc)
            else:
                verified = True
            finally:
                self.board = self.controller = None
        if not verified:
            # Keep the exclusive board lock across retries. The original fd is already closed.
            handle = lgpio.i2c_open(1, 0x40)
            errors = []
            try:
                for channel in CHANNELS:
                    off_high = 9 + 4*channel
                    try:
                        lgpio.i2c_write_byte_data(handle, off_high, 0x10)
                        value = lgpio.i2c_read_byte_data(handle, off_high)
                        if value < 0 or not value & 0x10:
                            raise OSError("PWM 仍启用")
                    except Exception as exc:
                        errors.append(f"S{channel} {exc}")
            finally:
                lgpio.i2c_close(handle)
            if errors:
                self.error = "，".join(errors)
                raise OSError(self.error)
        self.error = ""
        self.lock_file.close()
        self.lock_file = None
        if self.parked.commanded:
            self.parked.save([p if known else None for p,known in zip(self.angles(self.pos),self.known)])


class Ambient:
    """The TSL2591 interrupt is wired to BCM12. Leave both IRQ modes disabled."""
    def __init__(self):
        self.handle, self.value = None,None
        try:
            self.handle = lgpio.i2c_open(1,0x29)
            if lgpio.i2c_read_byte_data(self.handle,0xb2) != 0x50:
                raise OSError("TSL2591 ID")
            lgpio.i2c_write_byte_data(self.handle,0xa0,3)
        except Exception:
            self.close()

    def read(self):
        if self.handle is None: return
        try:
            if lgpio.i2c_read_byte_data(self.handle,0xb3) & 1:
                n, data = lgpio.i2c_read_i2c_block_data(self.handle,0xb4,4)
                self.value = [int.from_bytes(data[i:i+2],"little") for i in (0,2)] if n==4 else None
        except Exception:
            self.value = None

    def close(self):
        if self.handle is not None:
            lgpio.i2c_close(self.handle)
            self.handle = None
