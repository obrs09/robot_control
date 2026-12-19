"""One console-wide experiment at a time. Only the recorder thread writes files."""
import csv
import logging
import math
import os
import re
import secrets
import shutil
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path


LOG = logging.getLogger("lighting")
DIRECTORY = Path.home()/".local/state/lighting-console/experiments"
PERIOD = .1
MAX_SECONDS = 3600
MAX_BYTES = 512 * 1024**2
RESERVE = 128 * 1024**2
LABEL = r"[A-Za-z0-9\u4e00-\u9fff][A-Za-z0-9\u4e00-\u9fff _-]{0,47}"
FILE = re.compile(r"(?P<id>[0-9]{8}T[0-9]{6}Z-[a-f0-9]{8})_(?P<name>"+LABEL+r")\.csv(?P<partial>\.part)?")


class RecordingConflict(ValueError):
    pass


def utc(seconds):
    return datetime.fromtimestamp(seconds, timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


def cell(value):
    if isinstance(value, bool):
        return int(value)
    if isinstance(value, float):
        return round(value, 6) if math.isfinite(value) else None
    if isinstance(value, str):
        # One physical line per row also permits recovery of an interrupted final write.
        value = " ".join(value.splitlines())[:256]
        return "'" + value if value.lstrip().startswith(("=", "+", "-", "@")) else value
    return value if type(value) is int else None


def telemetry(state):
    """Allowlist scalar readings. Never serialize the complete state, images or credentials."""
    row = {}

    def fields(group, **columns):
        source = state.get(group) or {}
        for column, key in columns.items():
            if isinstance(key, tuple):
                values = source.get(key[0])
                row[column] = values[key[1]] if isinstance(values, (tuple, list)) and len(values)>key[1] else None
            else:
                row[column] = source.get(key)

    row.update(base_mode=state.get("base_mode"), pi_c=state.get("pi_c"),
               control_held=state.get("control_held"), notice=state.get("notice"),
               stop_pending="|".join(state.get("stop_pending", [])))
    for key, stamp in state.get("worker_stamps", {}).items():
        row[key+"_sample_s"] = stamp
    fields("base", base_online="online", base_direction="direction", odom_epoch="odom_epoch",
           base_link_state="link_state", base_reset_count="reset_count",
           base_reset_marker="reset_marker", base_discarded_bytes="discarded_bytes",
           base_last_reset_s="last_reset_s", base_recovered_s="recovered_s", base_wake_sent_s="wake_sent_s",
           stream_losses="stream_losses", stream_retries="stream_retries", serial_reopens="serial_reopens",
           last_rx_ms="last_rx_ms", last_valid_ms="last_valid_ms",
           odom_stamp_s="odom_stamp", wheel_cmd_left_mm_s=("requested_wheels",0),
           wheel_cmd_right_mm_s=("requested_wheels",1), encoder_left=("encoders",0), encoder_right=("encoders",1),
           wheel_target_left_mm_s=("target_wheels",0), wheel_target_right_mm_s=("target_wheels",1),
           wheel_sent_left_mm_s=("sent_wheels",0), wheel_sent_right_mm_s=("sent_wheels",1),
           wheel_encoder_left_mm_s=("encoder_mm_s",0), wheel_encoder_right_mm_s=("encoder_mm_s",1),
           velocity_window_ms="velocity_window_ms", center_travel_mm="center_travel_mm",
           odom_x_mm=("odom_mm",0), odom_y_mm=("odom_mm",1), heading_deg="heading_deg", travel_mm="travel_mm",
           battery_pct="percent", battery_v="volts", bump_drop_bits="bump", near_bits="near",
           near_left=("near_signals",0), near_left_front=("near_signals",1),
           near_left_center=("near_signals",2), near_right_center=("near_signals",3),
           near_right_front=("near_signals",4), near_right=("near_signals",5), wall_signal="wall_signal",
           forward_guard="forward_guard", arc_guard="arc_guard", follow_guard="follow_guard",
           wall="wall", virtual_wall="virtual_wall", overcurrent_bits="overcurrent", charger_bits="charger",
           cliff_left=("cliff",0), cliff_front_left=("cliff",1), cliff_front_right=("cliff",2), cliff_right=("cliff",3),
           guard="guard", zero_pending="zero_pending", stop_unconfirmed="stop_unconfirmed",
           last_zero_request_s="last_zero_request_s", last_zero_write_s="last_zero_write_s",
           last_zero_ack_s="last_zero_ack_s", last_zero_reason="last_zero_reason")
    fields("arc", arc_radius_m="radius_m", arc_estimated_m="estimated_m", arc_sweep_deg="sweep_deg",
           arc_using_last="using_last", arc_position_left_ms="position_left_ms",
           arc_direction="direction", arc_aligning="aligning", arc_reason="reason", arc_last_stop="last_stop",
           arc_align_deg="align_deg", arc_pan_gap_deg="pan_gap_deg", arc_camera_limited="camera_limited")
    detour = (state.get("arc") or {}).get("detour") or {}
    for field in ("phase", "direction", "side", "compact", "progress_cm", "length_cm", "target_cm",
                  "near_cm", "far_cm", "half_width_cm", "offset_cm", "start_cm", "rejoin_cm",
                  "rejoined", "finished", "failure"):
        row["detour_" + field] = detour.get(field)
    fields("follow", follow_goal_m="goal_m", follow_reference_m="reference_m", follow_estimated_m="estimated_m",
           follow_raw_m="raw_m", follow_range_rate_m_s="range_rate_m_s", follow_range_quality="range_quality",
           follow_range_method="range_method", follow_samples="samples", follow_calibrating="calibrating",
           follow_ready="ready", follow_waiting_frame="waiting_frame", follow_recovering="recovering",
           follow_bearing_deg="bearing_deg", follow_speed_mm_s="speed", follow_motion="motion",
           follow_running_id="run_id", follow_reason="reason", follow_last_stop="last_stop")
    fields("vision", vision_mode="mode", target="target", camera_live="live", detector_live="model_live",
           detector_percent="detector_percent", person_percent="person_percent",
           best_person_score="best_person_score", selected_score="selected_score",
           person_selection="selection", track_state="track_state", detector_size="detector_size",
           detector_height="detector_height", arc_crop="arc_crop", arc_box_check="arc_box_check",
           raw_box_height_px="raw_box_height_px",
           frame_transport="frame_transport", fetch_ms="fetch_ms", result_age_ms="result_age_ms",
           camera_fps="fps", detector_fps="detect_fps", inference_ms="inference_ms", frame_age_ms="frame_age_ms",
           frame_seq="sequence", capture_s="capture", image_w_px="width", image_h_px="height",
           people="people", faces="faces", detection_score="score", box_left_px=("box",0), box_top_px=("box",1),
           box_right_px=("box",2), box_bottom_px=("box",3), pitch_anchor_y_px="pitch_anchor_y")
    fields("camera_head", tracking="tracking", tracking_reason="track_reason",
           tracking_error_x_px=("offset",0), tracking_error_y_px=("offset",1))
    for head in ("camera", "lamp"):
        for i, axis in enumerate(("pan", "tilt")):
            prefix = head+"_"+axis
            fields(head+"_head", **{prefix+"_cmd_deg": ("position",i), prefix+"_target_deg": ("target",i),
                                    prefix+"_enabled": ("enabled",i)})
    fields("lamp_head", beam_est_elevation_deg="beam_elevation_deg")
    fields("lamp_sync", sync_mode="mode", sync_distance_mm="distance_mm", sync_note="note",
           sync_pan_deg=("angles",0), sync_tilt_deg=("angles",1), sync_beam_elevation_deg="beam_elevation_deg")
    fields("lift", lift_est_mm="mm", lift_target_mm="target", lift_direction="direction",
           lift_referenced="height_referenced", lift_ready="ready", lift_error="error")
    ambient = state.get("ambient")
    row["ambient_broadband"], row["ambient_ir"] = ambient if isinstance(ambient,(list,tuple)) and len(ambient)==2 else (None,None)
    return row


COLUMNS = ["experiment_id", "run_id", "utc", "monotonic_s", "elapsed_s", "row_type", "event", "reason",
           "sample_no", "missed_samples", "dropped_events", "initial_speed_setting_mm_s",
           *telemetry({"worker_stamps":dict.fromkeys(("base","lift","camera","lamp"))})]


@dataclass
class Run:
    id: str
    name: str
    speed: int | None
    start: float = field(default_factory=time.monotonic)
    stop: threading.Event = field(default_factory=threading.Event)
    events: deque = field(default_factory=lambda: deque(maxlen=256))
    samples: int = 0
    missed: int = 0
    dropped: int = 0
    marks: int = 0
    end: float | None = None
    error: str = ""
    reason: str = ""

    def enqueue(self, event, reason):
        if len(self.events) == self.events.maxlen:
            self.dropped += 1
        self.events.append((time.monotonic(), time.time(), event, reason))


class ExperimentRecorder:
    def __init__(self, sample, directory=None):
        self.directory = Path(directory or DIRECTORY)
        self.sample = sample
        self.lock = threading.Lock()  # Memory only. Never hold across I/O or a call to sample().
        self.run = self.thread = None
        self.closed = False

    def status(self):
        with self.lock:
            r = self.run
            if not r:
                return {"active":False}
            return dict(active=r.end is None, saving=r.end is None and r.stop.is_set(),
                        id=r.id, name=r.name, elapsed_s=round((r.end or time.monotonic())-r.start, 1),
                        samples=r.samples, marks=r.marks, missed=r.missed, dropped=r.dropped,
                        reason=r.reason, error=r.error)

    def _files(self):
        if not self.directory.is_dir():
            return
        for path in self.directory.iterdir():
            match = FILE.fullmatch(path.name)
            if match and not path.is_symlink() and path.is_file():
                try:
                    stat = path.stat()
                except FileNotFoundError:
                    continue  # The writer just published the completed CSV.
                yield path, dict(id=match["id"], name=match["name"], partial=bool(match["partial"]),
                                 bytes=stat.st_size, updated=utc(stat.st_mtime))

    def history(self):
        files = [item for _,item in self._files()]
        current = self.status()
        return sorted((f for f in files if not (current["active"] and f["id"]==current["id"])),
                      key=lambda f:f["updated"], reverse=True)

    def download(self, run_id):
        for path, item in self._files():
            if item["id"] != run_id:
                continue
            current = self.status()
            if current["active"] and run_id == current["id"]:
                raise RecordingConflict("请先结束记录，等待保存完成")
            with path.open("rb") as source:
                length = os.fstat(source.fileno()).st_size
                if item["partial"]:
                    source.seek(max(0, length-65536))
                    offset = source.tell()
                    length = offset + source.read().rfind(b"\n") + 1
                    if length <= offset:
                        raise RecordingConflict("中断的记录没有可恢复的数据")
            return path, length, item
        raise FileNotFoundError

    def start(self, name, speed=None):
        if not isinstance(name, str) or (name.strip() and not re.fullmatch(LABEL,name.strip())):
            raise ValueError("编号限 48 个汉字、字母、数字、空格、横线或下划线，首字须为汉字或字母数字")
        if speed is not None and (type(speed) is not int or not 25 <= speed <= 150):
            raise ValueError("初始速度设置无效")
        now = datetime.now(timezone.utc)
        run_id = now.strftime("%Y%m%dT%H%M%SZ-")+secrets.token_hex(4)
        with self.lock:
            if self.closed or (self.run and self.run.end is None):
                raise RecordingConflict("已有实验正在记录或保存")
            self.run = r = Run(run_id, name.strip() or now.strftime("EXP_%Y%m%d_%H%M%S"), speed)
            self.thread = threading.Thread(target=self._write, args=(r,), name="experiment-csv", daemon=True)
            try:
                self.thread.start()
            except RuntimeError:
                self.run = self.thread = None
                raise RecordingConflict("无法启动记录线程")
        return self.status()

    def event(self, event, reason=""):
        # Called on the control path. No formatting, file operations or waiting for the writer.
        with self.lock:
            r = self.run
            if r and r.end is None and not r.stop.is_set():
                r.enqueue(event, reason)

    def action(self, run_id, mark=False):
        with self.lock:
            r = self.run
            if not r or r.id != run_id or r.end is not None or r.stop.is_set():
                raise RecordingConflict("记录已变化，请刷新后重试")
            if mark:
                r.marks += 1
                r.enqueue("marker", str(r.marks))
            else:
                r.reason = "手动结束"
                r.stop.set()
        return self.status()

    def close(self):
        with self.lock:
            self.closed = True
            if self.run and self.run.end is None:
                self.run.reason = "驾驶台关闭"
                self.run.stop.set()
            thread = self.thread
        if thread:
            thread.join(timeout=2)

    def _write(self, r):
        filename = self.directory/(r.id+"_"+r.name+".csv")
        partial = filename.with_suffix(".csv.part")
        error = ""
        try:
            self.directory.mkdir(parents=True, exist_ok=True, mode=0o700)
            budget = MAX_BYTES-sum(item["bytes"] for _,item in self._files())
            if budget < 1024**2 or shutil.disk_usage(self.directory).free < RESERVE:
                raise RecordingConflict("实验存储空间不足，请先备份并整理旧记录")
            with partial.open("x", encoding="utf-8-sig", newline="") as out:
                self._capture(r, out, budget)
                out.flush()
                os.fsync(out.fileno())
            partial.replace(filename)
        except RecordingConflict as exc:
            error = str(exc)
        except Exception:
            LOG.exception("Experiment recording interrupted")
            error = "记录中断，请检查磁盘和历史记录中的可恢复数据"
        finally:
            with self.lock:
                r.end, r.error = time.monotonic(), error

    def _capture(self, r, out, budget):
        writer = csv.DictWriter(out, fieldnames=COLUMNS)
        writer.writeheader()

        def write(stamp, wall, event="", reason="", values=None):
            row = dict(experiment_id=r.name, run_id=r.id, utc=utc(wall), monotonic_s=stamp,
                       elapsed_s=stamp-r.start, row_type="event" if event else "sample",
                       event=event, reason=reason, missed_samples=r.missed, dropped_events=r.dropped,
                       initial_speed_setting_mm_s=r.speed)
            if values is not None:
                row.update(values, sample_no=r.samples+1)
            writer.writerow({key:cell(value) for key,value in row.items()})

        deadline = flush_at = r.start
        while True:
            with self.lock:
                stamp, wall = time.monotonic(), time.time()
                if stamp-r.start >= MAX_SECONDS:
                    r.reason = "已到单次记录时限"
                    r.stop.set()
                finished = r.stop.is_set()
                events, r.events = r.events, deque(maxlen=r.events.maxlen)
            for event in events:
                write(*event)
            if stamp >= deadline or not r.samples:
                skipped = max(0, int((stamp-deadline)/PERIOD))
                r.missed += skipped
                deadline += (skipped+1)*PERIOD
                write(stamp, wall, values=telemetry(self.sample()))
                r.samples += 1
            if finished:
                write(stamp, wall, "recording_end", r.reason)
                return
            if stamp >= flush_at:
                out.flush()
                flush_at = stamp+1
                if out.tell() >= budget or shutil.disk_usage(self.directory).free < RESERVE:
                    with self.lock:
                        r.reason = "已到存储上限，提前结束"
                        r.stop.set()
            r.stop.wait(max(0.,deadline-time.monotonic()))
