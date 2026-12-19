import logging
import secrets
import threading
import time
from concurrent.futures import TimeoutError as FutureTimeout
from dataclasses import dataclass
from pathlib import Path

from clean_button import CleanButton
from devices import Ambient, CameraHead, Lift, LightHead
from lamp_sync import Alignment, finite
from manual_arc import HOLD_TIME, ManualArc
from output_worker import Busy, OutputWorker
from box_follow import BoxFollow
from box_orbit import Trial
from person_view import FRAME_AGE, selected_person
from recording import ExperimentRecorder
from roomba import Roomba
from vision import DETECTORS, MODES, Vision, prepare_person_percent

LOG = logging.getLogger("lighting")
LEASE_SECONDS = 2.4
STOP_WAIT = .35
OUTPUT_NAMES = {"base": "底盘", "lift": "推杆", "camera": "相机云台", "lamp": "灯光云台"}


class StopUnconfirmed(RuntimeError):
    pass


@dataclass(frozen=True)
class LampSync:
    seq: int
    distance_mm: float | None  # None selects parallel optical axes.
    subject: str | None = None
    lock_id: int | None = None


def pending_outputs(stops):
    return {name: OUTPUT_NAMES[name] + (f"（{stop.error}）" if stop.error else "")
            for name, stop in stops.items() if not stop.done.is_set()}


def wait_for_stops(stops):
    deadline = time.monotonic() + STOP_WAIT
    for stop in stops.values():
        stop.done.wait(max(0., deadline - time.monotonic()))
    pending = pending_outputs(stops)
    if pending:
        raise StopUnconfirmed("停止尚未确认：" + "、".join(pending.values()))
    if any(stop.superseded for stop in stops.values()):
        raise Busy("该设备已有更新的指令")


class Control:
    def __init__(self):
        # This lock protects authorization and dispatch. Workers never do hardware I/O under it.
        self.lock = threading.RLock()
        self.recorder = ExperimentRecorder(lambda: self.snapshot(None, recording=True))
        self.clean_button = CleanButton(self.lock)
        self.alignment, self.alignment_error = Alignment.load()
        self.lamp_sync = self.sync_angles = None
        self.arc = self.follow = None
        self.orbit_trial = None
        self.sync_note = ""
        self.camera_release_seq, self.camera_release_at = 0, float("-inf")
        self.quit = threading.Event()
        self.roomba, self.lift, self.camera, self.lamp = Roomba(), Lift(), CameraHead(), LightHead(self.alignment)
        self.ambient, self.vision = Ambient(), Vision()
        self.owner = self.token = None
        self.last_seen, self.seq = 0., 0
        self.temp, self.notice = None, ""
        self.stops = {}
        self.outputs = {
            "base": OutputWorker("base-control", self.stop_base,
                                 self.base_state, self.output_fault, self.tick_base, close=self.roomba.close,
                                 initial_state={"online": False, "status": "等待串口"}),
            "lift": OutputWorker("lift-watchdog", self.lift.stop, self.lift.state,
                                 self.output_fault, lambda now, dt: self.lift.tick(now), close=self.lift.close),
            "camera": OutputWorker("camera-gimbal", self.stop_camera, self.camera.state,
                                   self.output_fault, self.tick_camera, initial_state=self.camera.state(probe=False)),
            "lamp": OutputWorker("light-gimbal", self.stop_lamp, self.lamp.state,
                                 self.output_fault, self.tick_lamp,
                                 initial_state=self.lamp.state(probe=False)),
        }
        for output in self.outputs.values():
            output.thread.start()
        self.thread = threading.Thread(target=self.monitor, name="lease-watchdog", daemon=True)
        self.sensors = threading.Thread(target=self.read_sensors, name="ambient-sensors", daemon=True)
        self.thread.start()
        self.sensors.start()

    def base_state(self):
        state = self.roomba.snapshot()
        if state.get("stop_unconfirmed") is True:
            # Observe the fault on the same worker that acknowledges a recovered base.
            with self.lock:
                if self.owner:
                    self.begin_halt("底盘停车未确认，已撤销控制")
        return state

    def stop_base(self):
        with self.lock:
            self.orbit_trial = None
            if self.arc:
                self.arc.release()
            if self.follow:
                self.follow.release()
        return self.roomba.drive(None, 0)

    def drive_manual(self, data):
        with self.lock:
            if self.orbit_trial:
                raise Busy("请先停止绕行试验")
            if self.follow:
                raise Busy("请切回手动驾驶后再用方向键")
            if self.arc and self.arc.center is not None:
                raise Busy("请先停车解锁，再手动调整车位")
        if "odom_epoch" in data:
            self.roomba.drive(data.get("direction"), data.get("speed"), data["odom_epoch"])
        else:
            self.roomba.drive(data.get("direction"), data.get("speed"))

    def trial_command(self, data):
        base = self.roomba.snapshot()
        with self.lock:
            now = time.monotonic()
            if (self.expire_locked(now) or not self.owner or self.token!=data.get("lease")
                    or self.arc or self.follow or self.lamp_sync or self.outputs["base"].stopping):
                raise Busy("绕行控制已变更")
            try:
                tracking = (self.orbit_trial.track_person if self.orbit_trial else data.get("track_person") is True)
                vision = self.vision.state()
                if not 0 <= now-data["stamp"] < .25 or self.vision.mode!=("follow" if tracking else "live") or not vision.get("live"):
                    raise ValueError("先确认实时画面和新鲜状态")
                tight = self.orbit_trial.tight if self.orbit_trial else data.get("course") in ("tight","edge")
                if tracking and (not vision.get("model_live") or vision.get("target")!="person"
                                 or vision.get("selection")!="highest" or vision["raw_age_ms"]>850
                                 or (not (tight and self.orbit_trial) and vision["frame_age_ms"]>850)
                                 or not all(self.outputs["camera"].state["enabled"])
                                 or self.outputs["camera"].stopping or self.outputs["camera"].state.get("error")):
                    raise ValueError("人体跟随或相机状态已过期")
                if tracking and tight:
                    if not self.vision.orbit_follow or (vision.get("detector_size"),vision.get("detector_height")) != (288,192):
                        raise ValueError("等待绕行人体检测")
                rec = self.recorder.status()
                if not rec["active"] or rec.get("dropped") or rec.get("error") or rec["id"]!=data.get("recording"):
                    raise ValueError("试验记录已中断")
                if data["action"]=="orbit_prepare":
                    if self.orbit_trial:
                        raise Busy("已准备绕行")
                    if (any(self.outputs["lamp"].state["enabled"]) or self.outputs["lift"].state["direction"]
                            or (not tracking and any(self.outputs["camera"].state["enabled"]))):
                        raise ValueError("其他设备未释放")
                    if tracking and (vision.get("selected_score") is None or
                                     not all(self.outputs["camera"].state["enabled"])):
                        raise ValueError("未确认相机云台已对准人体")
                    self.orbit_trial = Trial(base,data,now)
                    return
                if not self.orbit_trial:
                    raise Busy("试验已停止")
                trial = self.orbit_trial
                age = vision["frame_age_ms"] if tight else 0
                wheels = trial.update(base,data,now,age)
                expiry=now+.32
                if tight and any(wheels):
                    expiry=min(expiry,now+.849-max(age,vision["raw_age_ms"])/1000)
                self.roomba.drive_arc(*wheels,trial.epoch,expiry)
                if trial.finished:
                    self.recorder.event("orbit_finished","已并回原弧并在终点确认停稳")
            except ValueError as exc:
                if self.orbit_trial:
                    self.orbit_trial.failure = str(exc)
                    self.roomba.drive(None,0)
                    self.recorder.event("orbit_stop",str(exc))
                raise

    def update_person(self, session):
        # Read other workers' published samples outside the dispatch lock.
        base = self.roomba.snapshot()
        camera = self.outputs["camera"]
        with self.lock:
            if session is not (self.arc or self.follow):
                raise Busy("底盘模式已切换")
            # Serialize the observation with reselection and calibration reset.
            obs = self.vision.observation() if self.vision.mode == "follow" and self.vision.target == "person" else None
            sample = camera.sample if camera.stopping is None else (0., {})
            tray = self.alignment.tray_forward_mm if self.alignment else 0.
            session.update(base, sample, obs, getattr(self.camera, "layout", None), tray,
                           time.monotonic(), self.camera_release_at)
            # A keepalive can be the first reader of a missing exposure.
            # Retire its run before another request can see a recovered box.
            if session is self.follow and session.run_id is not None and session.lock_id is None:
                reason = "底盘已断流，请重新标定" if not base.get("online") else session.problem
                self.pause_follow(session, reason or "人体标定已失效")
        return base

    def trip_arc(self, arc, reason):
        # A new physical press is required even after a transient fault clears.
        arc.note = reason
        if arc.hold is not None:
            arc.release()
            self.outputs["base"].request_stop()
            self.recorder.event("arc_stop", reason)

    def tick_base(self, _now, _dt):
        with self.lock:
            arc, follow = self.arc, self.follow
            if (arc is None and follow is None) or self.expire_locked(time.monotonic()):
                return
        try:
            base = self.update_person(arc or follow)
        except Busy:
            return
        if follow:
            self.tick_follow(follow, base)
            return
        with self.lock:
            if arc is self.arc and arc.hold is not None:
                reason = arc.problem or base.get("arc_guard")
                if not reason and time.monotonic() >= arc.deadline:
                    reason = "圆弧按键续发超时，请松手重新按"
                if not reason and arc.waiting_for_turn(base):
                    return  # Only a planned zero. No wheel command while awaiting ACK.
                if not reason:
                    reason = "底盘已请求停车" if base.get("zero_pending") else base.get("guard")
                if reason:
                    self.trip_arc(arc, reason)
                    return
                if self.outputs["base"].stopping is not None:
                    return
                # Re-evaluate yaw and camera lag at the base worker rate. A
                # fresh image can never extend the operator's press deadline.
                try:
                    wheels = arc.wheels(arc.direction, arc.speed)
                except ValueError as exc:
                    self.trip_arc(arc, str(exc))
                    return
                expires = min(arc.deadline, arc.motion_until)
            else:
                return
        self.send_arc(arc, wheels, expires)

    def send_arc(self, arc, wheels, expires, *, report=False):
        try:
            self.roomba.drive_arc(*wheels, arc.epoch, expires)
        except ValueError as exc:
            with self.lock:
                # The last location can expire between tick_base and the
                # serial worker's own deadline check. Preserve the cause.
                reason = str(exc)
                if (reason.startswith("圆弧按压或画面已过期") and arc.miss and
                        expires==arc.position_until and time.monotonic()>=expires):
                    reason = "0.5 秒没有新的有效定位，请松手重新按"
                self.trip_arc(arc, reason)
            if report:
                raise

    def arc_command(self, data):
        with self.lock:
            arc = self.arc
            if arc is None:
                raise Busy("请先选择手控圆弧")
        base = self.update_person(arc)
        with self.lock:
            self.expire_locked(time.monotonic())
            if self.arc is not arc or self.token != data.get("lease"):
                raise Busy("圆弧控制权已改变")
            if data["action"] == "arc_lock":
                if "detour" in data and not isinstance(data["detour"], dict):
                    raise ValueError("请核对绕行参数")
                arc.lock(data.get("radius_m"), data["seq"], base, time.monotonic(), data.get("detour"))
                return
            if type(data.get("lock_id")) is not int or data["lock_id"] != arc.lock_id:
                raise Busy("请重新核对已锁定的圆心和半径")
            press, direction = data.get("press"), data.get("direction")
            if type(press) is not int or press != (arc.hold if arc.hold is not None else data["seq"]):
                raise Busy("原按压已结束，请松手重新按")
            try:
                if arc.hold is not None and (time.monotonic() >= arc.deadline or arc.direction != direction):
                    raise ValueError("请松开按键并停稳后重新按")
                reason = arc.problem or base.get("arc_guard")
                if not reason and arc.waiting_for_turn(base):
                    # Keep this physical press alive, without issuing any motion.
                    arc.deadline = time.monotonic() + HOLD_TIME
                    return
                reason = reason or base.get("guard")
                if reason or len(arc.sights) < 3 or base.get("zero_pending"):
                    raise ValueError(reason or "等待新的人体观测或停车确认")
                if arc.hold is None:
                    if base.get("direction") or base.get("requested_wheels") != [0, 0]:
                        raise ValueError("请先停稳底盘")
                    arc.aligning = True
                wheels = arc.wheels(direction, data.get("speed"))
            except ValueError as exc:
                self.trip_arc(arc, str(exc))
                raise
            arc.hold, arc.direction, arc.speed = press, direction, data["speed"]
            arc.deadline, arc.note = time.monotonic()+HOLD_TIME, ""
            expires = min(arc.deadline, arc.motion_until)
        self.send_arc(arc, wheels, expires, report=True)

    def pause_follow(self, follow, reason):
        if follow.run_id is not None:
            follow.release()
            follow.note = reason
            self.recorder.event("follow_stop", reason)
            return self.outputs["base"].request_stop()

    def tick_follow(self, follow, base):
        with self.lock:
            if self.follow is not follow or follow.run_id is None or self.expire_locked(time.monotonic()):
                return
            reason = "底盘已断流，请重新标定" if not base.get("online") else follow.problem or base.get("follow_guard")
            if not reason and follow.awaiting_frame(time.monotonic()):
                reason = "人体画面更新慢，底盘已暂停，收到新画面后请重新开始"
            if not reason and time.monotonic() >= follow.deadline:
                reason = "手机跟随续发超时"
            if reason or follow.lock_id is None:
                self.pause_follow(follow, reason or "人体标定已失效")
                return
            if base.get("zero_pending"):
                # Never build up an unseen ramp while waiting for a zero echo.
                follow.ramp = None
                follow.closing = False
                return
            wheels = follow.drive_motion(time.monotonic())
            follow.closing = wheels != (0, 0)
            epoch, expires = follow.epoch, min(follow.deadline, follow.last_capture+FRAME_AGE)
        try:
            self.roomba.drive_follow(*wheels, epoch, expires)
        except ValueError as exc:
            with self.lock:
                if self.follow is follow:
                    self.pause_follow(follow, str(exc))

    def follow_command(self, data):
        with self.lock:
            follow = self.follow
            if follow is None:
                raise Busy("请先选择定距跟随")
        base = self.update_person(follow)
        with self.lock:
            now = time.monotonic()
            self.expire_locked(now)
            if self.follow is not follow or self.token != data.get("lease"):
                raise Busy("跟随控制权已改变")
            action = data["action"]
            if action == "follow_lock":
                follow.request_calibration(data.get("reference_m"), data.get("distance_m"), data["seq"], base, now)
                return
            if type(data.get("lock_id")) is not int or data["lock_id"] != follow.lock_id:
                raise Busy("请先标定当前站立者")
            if action == "follow_goal":
                follow.set_goal(data.get("distance_m"))
                return
            if action == "follow_keepalive":
                if type(data.get("run_id")) is not int or follow.run_id != data["run_id"]:
                    raise Busy("上次跟随已结束")
                if now >= follow.deadline:
                    self.pause_follow(follow, "手机跟随续发超时")
                    raise Busy("跟随已超时，请重新开始")
            else:
                speed = data.get("speed")
                if not base.get("online") or follow.epoch != base.get("odom_epoch"):
                    raise Busy("等待底盘恢复，请重新标定")
                if follow.run_id is not None or base.get("zero_pending") or base.get("direction") or base.get("requested_wheels") != [0, 0]:
                    raise Busy("请先暂停并停稳底盘")
                if type(speed) is not int or not 25 <= speed <= 150:
                    raise ValueError("跟随最高轮速须在 25 至 150 mm/s 之间")
                reason = follow.problem or base.get("follow_guard") or base.get("guard")
                if reason:
                    raise ValueError(reason)
                if follow.awaiting_frame(now):
                    raise ValueError("等待新的人体画面，请稍后再开始")
                follow.speed, follow.run_id, follow.note = speed, data["seq"], ""
            follow.deadline = now+HOLD_TIME

    def release_camera_axes(self):
        try:
            self.camera.stop()
        finally:
            with self.lock:
                self.camera_release_at = time.monotonic()

    def stop_camera(self):
        try:
            self.release_camera_axes()
        finally:
            if self.vision.mode == "follow":
                self.vision.change("detect")

    def tick_camera(self, now, dt):
        if self.vision.mode == "follow":
            obs = self.vision.observation()
            trial = self.orbit_trial
            if (trial and trial.track_person and trial.started and not trial.failure and not trial.finished
                    and now-trial.last<.32 and obs.get("fresh") and 0<=now-obs.get("capture",0)<FRAME_AGE
                    and selected_person(obs) is None):
                # Only the camera worker moves the head. Project the fixed
                # centre during blind headings, then resume image feedback.
                self.camera.wait_for_target("按圆心方位寻找人体")
                self.camera.set(0,trial.pan)
                self.camera.tick(min(dt,.05))
            else:
                self.camera.track(obs, full_body=self.follow is not None)
        else:
            self.camera.tick(dt)

    def end_sync(self, reason):
        # Caller holds self.lock. Only the lamp worker changes PWM outputs.
        if self.lamp_sync is not None:
            self.lamp_sync = self.sync_angles = None
            self.sync_note = reason

    def stop_lamp(self):
        with self.lock:
            self.end_sync("灯光同步已关闭")
        self.lamp.stop()

    def camera_releasing(self, seq):
        # Also cancel an older enable still queued on the other worker.
        self.camera_release_seq = max(self.camera_release_seq,seq)
        self.camera_release_at = time.monotonic()
        stops = {}
        if self.orbit_trial and self.orbit_trial.track_person:
            self.orbit_trial.failure = "相机已释放"
            stops["base"] = self.outputs["base"].request_stop(through=seq)
        if self.arc:
            self.arc.camera_history.clear()
            self.arc.sights.clear()
            self.arc.aim = None
            self.arc.problem = "相机已释放，请重新开启人体跟随"
            if self.arc.hold is not None:
                self.arc.release()
                stops["base"] = self.outputs["base"].request_stop()
                self.recorder.event("arc_stop", self.arc.problem)
        if self.follow:
            self.follow.camera_history.clear()
            self.follow.invalidate("相机已释放")
            stop = self.pause_follow(self.follow, "相机已释放，请重新标定")
            if stop:
                stops["base"] = stop
        if self.lamp_sync is not None and self.lamp_sync.seq < seq:
            stop = self.outputs["lamp"].request_stop(through=seq)
            self.end_sync("相机云台已释放，同步已关闭")
            stops["lamp"] = stop
        return stops

    def sync_target(self, plan):
        camera = self.outputs["camera"]
        pose, height = camera.sample, self.outputs["lift"].sample
        if camera.stopping is not None or pose[0] <= self.camera_release_at:
            raise ValueError("等待相机云台更新当前指令角")
        if not self.lamp.ready():
            raise ValueError("灯光云台输出尚未就绪")
        if plan.subject:
            with self.lock:
                session = self.arc if plan.subject == "arc" else self.follow
                if session is None or session.lock_id != plan.lock_id:
                    raise ValueError("人体锁定已解除")
                return session.lamp_angles(self.alignment, height, self.lamp.limits, time.monotonic())
        return self.alignment.target(pose,height,self.lamp.limits,plan.distance_mm,time.monotonic())

    def enable_sync(self, data):
        mode = data.get("mode")
        distance = data.get("distance_mm") if mode == "point" else None
        if mode not in ("point","parallel","arc","follow"):
            raise ValueError("请选择有效的灯光同步模式")
        if mode == "point" and (not finite(distance) or distance <= 0):
            raise ValueError("请输入镜头到目标的正距离")
        if self.alignment_error:
            raise ValueError(self.alignment_error)
        subject = mode if mode in ("arc", "follow") else None
        lock_id = data.get("lock_id") if subject else None
        if subject and type(lock_id) is not int:
            raise ValueError("请先锁定人体参考")
        plan = LampSync(data["seq"], distance, subject, lock_id)
        self.sync_target(plan)  # Validate both axes before accepting or enabling either one.
        with self.lock:
            self.expire_locked(time.monotonic())
            session = self.arc if subject == "arc" else self.follow
            if (not self.owner or data.get("lease") != self.token or plan.seq <= self.camera_release_seq
                    or (subject and (session is None or session.lock_id != lock_id))):
                raise Busy("控制权或相机状态已变化，请重新开启同步")
            self.lamp_sync, self.sync_angles, self.sync_note = plan, None, ""

    def tick_lamp(self, _now, dt):
        with self.lock:
            plan = self.lamp_sync
            if plan is not None and self.expire_locked(time.monotonic()):
                return
        if plan is not None:
            try:
                angles = self.sync_target(plan)
                with self.lock:
                    if plan is not self.lamp_sync: return
                    changed = angles != self.sync_angles
                if changed:
                    self.lamp.aim(angles)
                    with self.lock:
                        if plan is not self.lamp_sync: return
                        self.sync_angles = angles
            except ValueError as exc:
                with self.lock:
                    self.end_sync(str(exc)+"，同步已关闭")
                self.lamp.stop()
                return
        self.lamp.tick(dt)

    def begin_halt(self, reason, event="halt"):
        # Caller holds self.lock. In-flight I/O must finish and be stopped by its own worker.
        self.recorder.event(event, reason)
        self.owner = self.token = None
        self.arc = self.follow = None
        self.orbit_trial = None
        self.vision.set_box_follow(False)
        self.end_sync(reason)
        self.clean_button.cancel(reason=reason if event in ("release", "all_stop") or reason=="控制连接超时"
                                 else "驾驶台已停机")
        if not any(not stop.done.is_set() for stop in self.stops.values()) and not self.quit.is_set():
            self.notice = reason
            self.stops = {name: output.request_stop() for name, output in self.outputs.items()}
        return self.stops

    def halt(self):
        with self.lock:
            stops = self.begin_halt("已释放控制", "all_stop")
        wait_for_stops(stops)

    def output_fault(self, exc):
        with self.lock:
            if not self.quit.is_set():
                self.begin_halt("设备故障：" + str(exc))
        LOG.error("Output fault: %s", exc)

    def expire_locked(self, now):
        if self.owner and now - self.last_seen >= LEASE_SECONDS:
            return self.begin_halt("控制连接超时")
        return {}

    def expire(self, now):
        with self.lock:
            stops = self.expire_locked(now)
        wait_for_stops(stops)

    def claim(self, identity):
        with self.lock:
            now = time.monotonic()
            self.expire_locked(now)
            pending = pending_outputs(self.stops)
            if pending:
                raise Busy("停止尚未确认：" + "、".join(pending.values()))
            if self.owner or self.quit.is_set():
                raise Busy("当前无法接管，请等待原窗口释放控制")
            self.owner, self.token = identity, secrets.token_urlsafe(22)
            self.camera_release_seq = 0
            self.last_seen, self.seq, self.notice = now, 0, ""
            return self.token

    def check(self, identity, data):
        now = time.monotonic()
        self.expire_locked(now)
        if not self.token or self.owner != identity or data.get("lease") != self.token:
            raise Busy("本窗口尚未接管，请点击「接管控制」")
        return now

    def heartbeat(self, identity, data):
        with self.lock:
            self.last_seen = self.check(identity, data)

    def release(self, identity, data):
        with self.lock:
            self.check(identity, data)
            stops = self.begin_halt("已释放控制", "release")
        wait_for_stops(stops)

    def manual_head(self, name, action, data):
        if name == "lamp" and self.lamp_sync is not None:
            raise Busy("请先关闭灯光同步，再手动调灯")
        head = self.camera if name == "camera" else self.lamp
        if action == "center":
            head.center()
        else:
            axis = data.get("axis")
            if axis not in ("pan", "tilt"):
                raise ValueError("请选择水平或俯仰轴")
            index = 0 if axis == "pan" else 1
            if action == "head_reference":
                if name=="camera" and self.vision.mode=="follow":
                    raise ValueError("请先退出跟随，再核对轴位置")
                head.reference(index, data.get("degrees"))
                return
            head.set(index, data.get("degrees"))
        if name == "camera" and self.vision.mode == "follow":
            self.vision.change("detect")

    def vision_mode(self, mode, seq, orbit=False):
        if mode not in MODES:
            raise ValueError("无效的摄像机模式")
        self.vision.require_mode(mode)
        if orbit:
            with self.lock:
                if (mode!="follow" or self.vision.target!="person" or self.vision.mode!="live"
                        or self.arc or self.follow or not self.recorder.status()["active"]):
                    raise ValueError("请在停车、实时画面和记录开启时准备绕行")
                self.vision.set_box_follow(True,orbit=True)
        elif self.vision.orbit_follow:
            self.vision.set_box_follow(False)
        if mode == "follow" and self.vision.mode != "follow":
            self.camera.start_follow()
        elif mode != "follow" and self.vision.mode == "follow":
            with self.lock:
                linked_stops = self.camera_releasing(seq)
            self.release_camera_axes()
            wait_for_stops(linked_stops)
        self.vision.change(mode)

    def select_target(self, target):
        if not isinstance(target,str) or target not in DETECTORS:
            raise ValueError("请选择人体或人脸")
        # Decide on the camera worker. A selector from an old page cannot re-arm a stopped head.
        mode = "follow" if self.vision.mode == "follow" else "detect"
        self.vision.require_mode(mode,target)
        if mode == "follow" and self.vision.target != target:
            self.camera.start_follow()
        self.vision.change(mode,target)

    def person_selection(self, data):
        with self.lock:
            self.expire_locked(time.monotonic())
            if not self.owner or data.get("lease") != self.token:
                raise Busy("控制权已改变")
            if self.vision.target!="person" or data.get("selection") not in ("highest","locked"):
                raise ValueError("请选择有效的人体选人模式")
            if self.follow and self.follow.run_id is not None:
                raise Busy("先暂停跟随再选人")
            if self.arc and self.arc.lock_id is not None:
                raise Busy("先解锁圆心再选人")
            self.vision.select_person(data["selection"])
            if self.follow:
                self.follow.invalidate("已重新选人")
            if self.arc:
                self.arc.sights.clear()
                self.arc.problem = "等待新的选人结果"
            self.recorder.event("person_selection",data["selection"])

    def person_confidence(self, data):
        percent = data.get("percent")
        detector = data.get("detector_percent", self.vision.detector_percent)
        with prepare_person_percent(percent,detector) as path:
            with self.lock:
                self.expire_locked(time.monotonic())
                if not self.owner or data.get("lease") != self.token:
                    raise Busy("控制权已改变")
                if self.vision.target != "person":
                    raise Busy("请先选择人体")
                if (self.follow and self.follow.run_id is not None) or (self.arc and self.arc.hold is not None):
                    raise Busy("请先暂停底盘再调整人体置信度")
                if self.arc and self.arc.lock_id is not None:
                    raise Busy("请先解锁圆心再调整人体置信度")
                if percent == self.vision.person_percent and detector == self.vision.detector_percent:
                    return
                self.vision.apply_person_percent(percent,path,detector)
                if self.follow:
                    self.follow.invalidate("人体置信度已改变")
                if self.arc:
                    self.arc.sights.clear()
                    self.arc.problem = "等待新的人体观测"

    def focus(self):
        if not self.vision.state()["live"]:
            raise ValueError("等待相机开始出图后再对焦")
        self.vision.focus()

    def command_output(self, data):
        """Return the serialized device and action. None requests a confirmed stop."""
        action = data.get("action")
        if action in ("orbit_prepare","orbit_tick"):
            return "base", lambda: self.trial_command(data)
        if action == "drive_stop": return "base", None
        if action in ("base_mode", "arc_unlock", "follow_unlock"): return "base", None
        if action == "lift_stop": return "lift", None
        if action == "drive":
            return "base", lambda: self.drive_manual(data)
        if action in ("arc_lock", "arc_drive"):
            return "base", lambda: self.arc_command(data)
        if action in ("follow_lock", "follow_goal", "follow_start", "follow_keepalive"):
            return "base", lambda: self.follow_command(data)
        if action == "lift":
            direction = data.get("direction")
            if direction not in ("extend", "retract"):
                raise ValueError("无效的推杆方向")
            return "lift", lambda: self.lift.jog(1 if direction == "extend" else -1)
        if action == "lift_zero": return "lift", self.lift.zero
        if action == "lift_reference" and "mm" in data:
            return "lift", lambda: self.lift.reference(data["mm"])
        if action == "lift_target": return "lift", lambda: self.lift.go(data.get("mm"))
        if action == "lamp_sync":
            return "lamp", None if data.get("mode") == "off" else lambda: self.enable_sync(data)
        if action in ("head", "center", "head_stop", "head_reference"):
            name = data.get("head")
            if name not in ("camera", "lamp"):
                raise ValueError("请选择云台")
            if action == "head_stop": return name, None
            return name, lambda: self.manual_head(name, action, data)
        if action == "vision": return "camera", lambda: self.vision_mode(data.get("mode"),data["seq"],data.get("orbit") is True)
        if action == "vision_target": return "camera", lambda: self.select_target(data.get("target"))
        if action == "person_confidence": return "camera", lambda: self.person_confidence(data)
        if action == "person_selection": return "camera", lambda: self.person_selection(data)
        if action == "focus": return "camera", self.focus
        raise ValueError("未知控制指令")

    def check_fresh_command(self, data, now):
        if data["seq"] <= self.seq:
            raise Busy("已忽略较早的指令")
        stamp = data.get("stamp")
        if type(stamp) not in (int, float) or not 0 <= now-stamp <= 1.5:
            raise Busy("状态更新超时，请重新操作")
        return stamp

    def act(self, identity, data):
        with self.lock:
            now = self.check(identity, data)
            seq = data.get("seq")
            if type(seq) is not int or seq <= 0:
                raise Busy("已忽略较早的指令")
            if self.orbit_trial and data.get("action") not in ("orbit_tick","drive_stop","head_stop","lift_stop"):
                raise Busy("请先停止绕行试验")
            if data.get("action") in ("press_clean", "wake_base"):
                self.check_fresh_command(data, now)
                wake = data["action"] == "wake_base"
                def authorize(commit=False):
                    self.check(identity, data)
                    if self.arc or self.follow or self.outputs["base"].stopping:
                        raise Busy("请先停车并切回手动驾驶后再按 CLEAN")
                    try:
                        self.roomba.authorize_button(wake, commit=commit)
                    except ValueError as exc:
                        raise Busy(str(exc)) from exc
                authorize()
                self.clean_button.request(seq, lambda: authorize(commit=True))
                self.seq, self.last_seen = seq, now
                return
            name, action = self.command_output(data)
            if action is None:
                change_mode = data["action"] in ("base_mode", "arc_unlock", "follow_unlock")
                if change_mode:
                    self.check_fresh_command(data, now)
                    mode = {"arc_unlock":"arc","follow_unlock":"follow"}.get(data["action"], data.get("mode"))
                    if (mode not in ("manual", "arc", "follow") or (data["action"] == "arc_unlock" and not self.arc)
                            or (data["action"] == "follow_unlock" and not self.follow)):
                        raise ValueError("无效的底盘模式")
                    reference = None
                    if data["action"] == "arc_unlock" and self.arc.center is not None and not self.arc.invalid_lock:
                        reference = (self.arc.epoch, self.arc.center)
                    next_arc = ManualArc(reference) if mode == "arc" else None
                    next_follow = BoxFollow() if mode == "follow" else None
                stops = {name:self.outputs[name].request_stop(through=seq)}
                self.recorder.event(data["action"], mode if change_mode else name)
                if name == "base" and self.follow:
                    self.follow.release()
                if change_mode:
                    self.arc, self.follow = next_arc, next_follow
                    self.vision.set_box_follow(self.follow is not None or self.arc is not None,
                                               arc=self.arc is not None)
                    if self.lamp_sync and self.lamp_sync.subject:
                        stops["lamp"] = self.outputs["lamp"].request_stop(through=seq)
                        self.end_sync("人体已解锁，灯光联动已关闭")
                if name == "camera":
                    stops.update(self.camera_releasing(seq))
            else:
                stamp = self.check_fresh_command(data, now)
                moves = (data["action"] in ("drive", "arc_drive", "arc_lock", "orbit_tick", "follow_lock", "follow_start", "follow_keepalive",
                                            "lift", "lift_target", "head", "center", "lamp_sync")
                         or (data["action"] == "vision" and data.get("mode") == "follow"))
                result = self.outputs[name].submit(seq, action, stamp + 1.5, moves)
                if self.follow and name == "camera" and (data["action"] in ("head", "center")
                        or (data["action"] == "vision_target" and data.get("target") != "person")
                        or (data["action"] == "vision" and data.get("mode") != "follow")):
                    self.follow.invalidate("相机跟随设置已改变")
                    self.pause_follow(self.follow, "相机跟随设置已改变，请重新标定")
            if name == "base":
                self.clean_button.cancel(through=seq, reason="已收到停车请求" if data["action"]=="drive_stop"
                                         else "底盘操作已改变")
            self.seq = max(seq, self.seq)
            self.last_seen = now
        if action is None:
            try:
                wait_for_stops(stops)
            except StopUnconfirmed:
                with self.lock:
                    if self.token == data["lease"]:
                        self.begin_halt("局部停止尚未确认")
                raise
        else:
            try:
                result.result(timeout=1.5)
            except FutureTimeout as exc:
                with self.lock:
                    if self.token == data["lease"]:
                        self.begin_halt("设备响应超时")
                raise StopUnconfirmed("设备响应超时，请查看停止状态") from exc

    def monitor(self):
        while not self.quit.wait(.025):
            with self.lock:
                self.expire_locked(time.monotonic())

    def read_sensors(self):
        try:
            while not self.quit.is_set():
                try:
                    self.temp = round(int(Path("/sys/class/thermal/thermal_zone0/temp").read_text())/1000, 1)
                except (OSError, ValueError):
                    self.temp = None
                self.ambient.read()
                self.quit.wait(1.)
        finally:
            self.ambient.close()

    def snapshot(self, identity, *, recording=False):
        with self.lock:
            now = time.monotonic()
            if not recording:
                if identity:
                    self.roomba.view_until = now + 5.
                self.expire_locked(now)
            pending = pending_outputs(self.stops)
            ownership = "yours" if self.owner == identity else "busy"
            if not self.owner and not pending:
                ownership = "free"
            notice = "停止尚未确认：" + "、".join(pending.values()) if pending else self.notice
            plan = self.lamp_sync
            base_mode = "follow" if self.follow else "arc" if self.arc else "manual"
            arc = self.arc.state() if self.arc else {"mode":base_mode}
            if self.orbit_trial:
                base_mode, arc = "arc", self.orbit_trial.state()
            follow = self.follow.state() if self.follow else None
            sync = dict(mode=(plan.subject if plan.subject else
                              "parallel" if plan.distance_mm is None else "point") if plan else "off",
                        distance_mm=plan.distance_mm if plan else None, angles=self.sync_angles,
                        beam_elevation_deg=self.alignment.beam_elevation(self.sync_angles[1]) if self.sync_angles else None,
                        error=self.alignment_error, note=self.sync_note)
            held = self.owner is not None
        samples = {key:worker.sample for key,worker in self.outputs.items()}
        state = dict(stamp=now, control=ownership, base=samples["base"][1],
                     lift=samples["lift"][1], camera_head=samples["camera"][1],
                     lamp_head=samples["lamp"][1], pi_c=self.temp,
                     ambient=self.ambient.value, notice=notice, stop_pending=list(pending),
                     lamp_sync=sync,base_mode=base_mode,arc=arc,follow=follow)
        if recording:
            state.update(worker_stamps={key:value[0] for key,value in samples.items()},
                         control_held=held, vision=self.vision.state(recording=True))
        else:
            state.update(vision=self.vision.state(), clean_button=self.clean_button.state(),
                         recording=self.recorder.status())
        return state

    def close(self):
        with self.lock:
            if self.quit.is_set():
                return
            stops = self.begin_halt("驾驶台正在关闭")
            self.quit.set()
        try:
            wait_for_stops(stops)
        except StopUnconfirmed as exc:
            LOG.error("%s", exc)
        for output in self.outputs.values():
            output.close()
        for output in self.outputs.values():
            output.thread.join(timeout=.5)
        self.thread.join(timeout=.5)
        self.sensors.join(timeout=.5)
        self.recorder.close()
        self.vision.close()
