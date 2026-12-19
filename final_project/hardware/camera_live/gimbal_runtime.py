"""Waveshare output and calibrated two-axis image centering shared by console and trials."""
from collections import deque
import fcntl
import json
import math
import os
from pathlib import Path
import time

import numpy as np

DIRECTORY = Path("/run/user") / str(os.getuid())
VIEW_FILE = DIRECTORY / "waveshare-pan-view.json"
CHANNELS = (1, 0)
RANGE_FILE = Path(__file__).resolve().with_name("gimbal-range.json")


class Waveshare:
    def __init__(self, limits=(10,10)):
        self.position = np.zeros(2)
        self.known = np.zeros(2, dtype=bool)
        self.limits = np.array(limits,dtype=float)
        self.pan_zero = 0.
        self.pan_scale = None
        self.pitch_map = None
        self.phase = "PAN"
        self.has_output = False
        self.has_pan_reference = False
        self.last_pan_visual_check = 0.
        self.tracking_state = None
        if RANGE_FILE.exists():
            clearance=json.loads(RANGE_FILE.read_text())
            self.pan_zero = float(np.clip(clearance.get("pan_zero_deg",0),0,self.limits[0]))
            self.has_pan_reference = "pan_zero_deg" in clearance
            self.pan_scale = clearance.get("pan_image_px_per_degree")
            self.pitch_map = clearance.get("tilt_pitch_map")
            log_name = clearance.get("pan_visual_check_log")
            if log_name and (DIRECTORY / Path(log_name).name).is_file():
                stamp = float(clearance.get("last_pan_visual_check",0.))
                if 0 < stamp <= time.monotonic():
                    self.last_pan_visual_check = stamp
            if clearance.get("operator_tilt_hold"):
                self.limits[1]=0
            elif "ribbon_tilt_max_deg" in clearance:
                self.limits[1]=min(self.limits[1],clearance["ribbon_tilt_max_deg"])
        self.enabled = self.limits > 0
        self.fd = os.open("/dev/i2c-1", os.O_RDWR)
        try:
            fcntl.ioctl(self.fd, 0x0703, 0x40)
            self.restore()
        except BaseException:
            os.close(self.fd)
            raise

    def restore(self):
        try:
            parked = json.loads(VIEW_FILE.read_text())
        except (FileNotFoundError, ValueError):
            return
        if not isinstance(parked, dict) or parked.get("active") is not False:
            return
        axes = parked.get("axes", [parked.get("absolute"), parked.get("tilt_down")])
        if not isinstance(axes, list) or len(axes) != 2: return
        for i, (angle, channel) in enumerate(zip(axes, CHANNELS)):
            if type(angle) not in (float, int) or not 0 <= angle <= self.limits[i]: continue
            high = self.read(9+4*channel)
            low = self.read(8+4*channel)
            ticks = self.ticks(angle)
            if not high & 0x10 or low != (ticks & 255): continue
            # Older stop paths discarded the four high counter bits. Accept an
            # old record only if its low byte identifies a unique in-range pulse.
            ambiguous = ticks-256 >= self.ticks(0) or ticks+256 <= self.ticks(self.limits[i])
            if "axes" in parked or high & 15:
                if (high & 15) != ticks >> 8: continue
            elif ambiguous:
                continue
            self.position[i], self.known[i] = angle, True

    @staticmethod
    def ticks(angle):
        return int((501+(2000/180)*angle)*4096/20000)

    def read(self, register):
        os.write(self.fd, bytes([register]))
        return os.read(self.fd, 1)[0]

    def write(self, register, *values):
        data = bytes([register, *values])
        if os.write(self.fd, data) != len(data):
            raise OSError("Short I2C write")

    def publish(self, active, requested_pan=None):
        record=dict(active=active,phase=self.phase,absolute=round(float(self.position[0]),2),
                    relative=round(float(self.position[0]-self.pan_zero),2),zero=self.pan_zero,
                    stamp=time.monotonic(), axes=[float(v) if known else None for v,known in zip(self.position,self.known)])
        if self.enabled[1] and self.phase in ("CENTER","TRACK"):
            record["tilt_down"] = round(float(self.position[1]), 2)
            if self.pitch_map:
                raw, pitch = np.array(self.pitch_map).T
                record["pitch_deg"] = round(float(np.interp(self.position[1],raw,pitch)),1)
            record["tracking_state"] = self.tracking_state
        if requested_pan is not None:
            record["requested_relative"]=round(float(requested_pan-self.pan_zero),2)
            record["limited"]=abs(float(requested_pan-self.position[0]))>.01
        temp=VIEW_FILE.with_suffix(".tmp")
        temp.write_text(json.dumps(record))
        temp.replace(VIEW_FILE)

    def enable(self):
        mode = self.read(0)
        for index,ch in enumerate(CHANNELS):
            if not self.enabled[index]:
                self.write(6+4*ch+3, 0x10)
        if self.read(0xfe) != 121 or mode & 0x10:
            # Frequency is shared on the HAT. Do not retime active unrelated channels.
            for ch in range(2,16):
                on_lo, on_hi, off_lo, off_hi = [self.read(6+ch*4+i) for i in range(4)]
                if not off_hi & 0x10 and (on_hi & 0x10 or (on_lo,on_hi)!=(off_lo,off_hi)):
                    raise RuntimeError(f"Another PWM channel is active: {ch}")
            for ch in CHANNELS:
                self.write(6+4*ch+3, 0x10)
            self.write(0, (mode & 0x6f) | 0x30)
            self.write(0xfe, 121)  # 25 MHz / (4096 * 50 Hz) - 1, rounded
        self.write(0, (mode & 0x6f) | 0x20)
        time.sleep(.003)
        if self.read(0xfe) != 121 or self.read(0) & 0x10:
            raise RuntimeError("50 Hz PWM oscillator did not start")
        if (self.read(1) & 0x14) != 4:
            raise RuntimeError("Unexpected Waveshare output configuration")
        self.has_output=True
        self.move(self.position, force=True)

    def move(self, requested, force=False):
        target = np.clip(requested, 0, self.limits)
        for i, channel in enumerate(CHANNELS):
            if self.enabled[i] and (force or target[i] != self.position[i]):
                ticks = self.ticks(target[i])
                self.known[i] = False
                self.write(6+4*channel, 0, 0, ticks & 255, ticks >> 8)
                self.position[i] = target[i]
                self.known[i] = True
        self.publish(self.has_output,requested[0])

    def ramp(self, target):
        start = self.position.copy()
        target = np.clip(target,0,self.limits)
        steps = max(1, math.ceil(np.max(np.abs(np.asarray(target)-start))))
        for step in range(1, steps+1):
            self.move(start+(np.asarray(target)-start)*step/steps)
            time.sleep(.075)

    def release(self):
        try:
            for i,ch in enumerate(CHANNELS):
                high = self.ticks(self.position[i]) >> 8 if self.known[i] else 0
                self.write(6+4*ch+3, 0x10 | high)
            if not all(self.read(6+4*ch+3) & 0x10 for ch in CHANNELS):
                raise RuntimeError("Could not verify PWM off")
            if self.has_output:
                self.has_output=False
                self.publish(False)
        finally:
            os.close(self.fd)


class ImageCentering:
    """Only act on detections exposed after the previous physical correction."""

    def __init__(self, matrix, position, bounds=None):
        self.matrix = np.asarray(matrix, dtype=float)
        self.bounds = bounds
        if self.matrix.shape != (2,2) or np.shape(position) != (2,):
            raise ValueError("Two-axis image motion calibration is required")
        self.settled_after = -math.inf
        self.reset_target()

    def effective_limits(self, board):
        if self.bounds is None:
            return np.zeros(2), board.limits
        lower, upper = self.bounds.T
        return lower, np.minimum(upper, board.limits)

    def reset_target(self):
        # A lost target clears its history, but a moving servo still needs to settle.
        self.last_capture = None
        self.samples = [deque(maxlen=3), deque(maxlen=3)]
        self.direction = np.zeros(2, dtype=int)
        self.pending_direction = np.zeros(2, dtype=int)
        self.last_bearing = None
        self.pitch_source = None

    def update(self, board, row, error, valid, dims, *, move=None):
        stamp = row["capture"]
        if self.last_capture is not None and stamp-self.last_capture > .95:
            self.reset_target()
        if self.last_capture is not None and stamp <= self.last_capture:
            return "settling"
        self.last_capture = stamp
        if stamp < self.settled_after:
            return "settling"

        engage = dims * np.array([.045, .050])
        release = dims * np.array([.022, .025])
        filtered = np.zeros(2)
        for axis, history in enumerate(self.samples):
            if valid[axis]:
                history.append(float(error[axis]))
                filtered[axis] = np.median(history)
            else:
                history.clear()

        # A new correction or a reversal needs two settled frames on the same
        # side. Continuing an established correction uses the smaller stop band.
        side = np.sign(filtered).astype(int)
        still_out = valid & (side*error > release)
        continuing = still_out & (self.direction == side) & (np.abs(filtered) > release)
        wanting = still_out & ~continuing & (np.abs(filtered) >= engage) & (side*error >= engage)
        starting = wanting & (self.pending_direction == side)
        active = continuing | starting
        self.direction = np.where(active, side, 0)
        self.pending_direction = np.where(wanting & ~starting, side, 0)
        row["filtered_error_px"] = filtered.round(1).tolist()
        row["correction_axes"] = active.tolist()

        if valid[0] and board.pan_scale:
            scale = board.pan_scale
            bearing = board.position[0] - np.sign(scale)*math.degrees(
                math.atan(filtered[0]/(abs(scale)*180/math.pi)))
            row["target_bearing_deg"] = round(float(bearing-board.pan_zero), 2)
            if self.last_bearing is not None:
                previous_stamp, previous_bearing = self.last_bearing
                row["estimated_bearing_rate_deg_s"] = round(float((bearing-previous_bearing)/(stamp-previous_stamp)), 2)
            self.last_bearing = stamp,bearing
        else:
            self.last_bearing = None

        if not np.any(active):
            if np.any(wanting):
                return "acquiring"
            return "centered" if np.all(valid) else "axis_hold"

        residual = side * np.maximum(np.abs(filtered)-.45*release, 0.)
        if active.all():
            correction = np.linalg.solve(self.matrix, residual)
        else:
            correction = np.zeros(2)
            scale = self.matrix.diagonal().copy()
            if not board.enabled[1] and board.pan_scale:
                scale[0] = board.pan_scale
            correction[active] = residual[active]/scale[active]
        gain = np.where(np.abs(filtered) > 1.35*engage, [.76, .68], [.57, .54])
        step = np.clip(-gain*correction, [-12., -6.], [12., 6.])
        requested = board.position + step
        lower, upper = self.effective_limits(board)
        target = np.clip(requested, lower, upper)
        row["limited"] = (np.abs(requested-target)>.08).tolist()

        # The HAT has about 0.44 degrees per PWM count. Do not alternate
        # neighboring counts to chase detector noise. Allow a final boundary count.
        for axis in range(2):
            counts = abs(Waveshare.ticks(target[axis])-Waveshare.ticks(board.position[axis]))
            at_boundary = target[axis] == lower[axis] or target[axis] == upper[axis]
            if counts == 0 or (counts == 1 and not at_boundary):
                target[axis] = board.position[axis]
        travel = float(np.max(np.abs(target-board.position)))
        if travel == 0:
            return "limit" if any(row["limited"]) else "axis_hold"

        if move is None:
            board.move(target)
        else:
            travel = max(travel, move(target))
        # Use Pi monotonic times on both sides of the comparison. By the time a
        # detection arrives, its image may predate even the last motor command.
        issued = time.monotonic()
        self.settled_after = issued + .25 + travel/65.
        row["command_monotonic"] = issued
        row["next_capture_after"] = self.settled_after
        for history in self.samples:
            history.clear()
        self.pending_direction[active] = 0
        return "follow"
