"""One CSI capture shared by every viewer and the on-board detector."""
import json
import os
import signal
import subprocess
import tempfile
import threading
import time
from contextlib import contextmanager
from pathlib import Path
from urllib.request import Request, urlopen

from person_view import DEFAULT_DETECTOR_PERCENT, DEFAULT_PERSON_PERCENT, MIN_PERSON_PERCENT, primary_person, selected_person

CAMERA = Path(os.environ.get("LIGHTING_CAMERA", Path.home()/".local/share/roomba-camera"))
RAW, MODEL, FACE = 8765, 8766, 8767
MODES = ("off","live","detect","follow")
DETECTORS = {"person": "person_preview", "face": "face_preview"}
PORTS = {"preview": RAW, "person_preview": MODEL, "face_preview": FACE}
STARTUP_GRACE = {"preview": 12., "person_preview": 25., "face_preview": 25.}
STALL_SECONDS = {"preview": 4., "person_preview": 7., "face_preview": 7.}
RETRY_SECONDS = 6.
PERSON_SETTING = Path.home()/".config/lighting-console/person-confidence.json"


def valid_percent(value):
    return type(value) is int and MIN_PERSON_PERCENT <= value <= 100


@contextmanager
def prepare_person_percent(value, detector_percent=DEFAULT_DETECTOR_PERCENT):
    """Prepare the file outside the control lock. Only the current owner may commit it."""
    if not valid_percent(value) or not valid_percent(detector_percent):
        raise ValueError("检测和跟随最低分须为 1 至 100 的整数百分比")
    if detector_percent > value:
        raise ValueError("检测最低分不能高于跟随最低分")
    path = None
    try:
        PERSON_SETTING.parent.mkdir(parents=True,exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=PERSON_SETTING.parent,mode="w",delete=False) as stream:
            path = Path(stream.name)
            json.dump(dict(detector_percent=detector_percent,person_percent=value),stream)
        yield path
    except OSError as exc:
        raise ValueError("无法保存人体置信度，请检查设置目录") from exc
    finally:
        if path is not None:
            path.unlink(missing_ok=True)


def unavailable_modes(camera, target="person"):
    stage = "stage_08a_person_detection"
    roots = (camera.parent.parent/stage, Path.home()/"lighting_robot_pi/vision"/stage)
    detection = next((p for p in roots if (p/"lighting_person_detection").is_dir()), roots[0])
    required = {"live": [camera/"preview.py", camera/"v4l2_frames.py",camera/"latest_frame.py"],
                "detect": [camera/"person_preview.py", detection/"lighting_person_detection/detector.py",
                           detection/"lighting_person_detection/detector_config.py", detection/"config/detector.json",
                           detection/"config/weights.sha256", detection/"assets/weights/yolox_nano.onnx"],
                "follow": [camera/"gimbal_runtime.py", camera/"gimbal-range.json"]}
    face_error = ""
    if target == "face":
        required["detect"] = [camera/"person_preview.py", camera/"face_detector.py"]
        try:
            from face_detector import weights_file
            required["detect"].append(weights_file(camera/"yunet")[0])
        except ImportError:
            face_error = "缺少人脸检测组件"
        except RuntimeError as exc:
            face_error = str(exc)
    required["detect"].append(camera/"person_track.py")
    unavailable = {}
    missing = []
    for mode, files in required.items():
        missing += [p.name for p in files if not p.is_file()]
        if missing: unavailable[mode] = "缺少 " + "、".join(missing)
    if face_error:
        for mode in ("detect","follow"):
            unavailable.setdefault(mode,face_error)
    return unavailable


def camera_json(port):
    with urlopen(f"http://127.0.0.1:{port}/status",timeout=.4) as response:
        return json.load(response)


class Vision:
    orbit_follow = orbit_input = False
    person_percent = DEFAULT_PERSON_PERCENT
    detector_percent = DEFAULT_DETECTOR_PERCENT
    selection = "highest"

    def __init__(self):
        try:
            saved = json.loads(PERSON_SETTING.read_text())
            # Older installations saved only the tracking percentage.
            detector, person = DEFAULT_DETECTOR_PERCENT, saved
            if isinstance(saved,dict):
                detector, person = saved.get("detector_percent"), saved.get("person_percent")
            if valid_percent(detector) and valid_percent(person) and detector <= person:
                self.detector_percent, self.person_percent = detector, person
        except (OSError,ValueError):
            pass
        self.mode = "off"
        self.target, self.generation, self.since = "person", 0, 0.
        self.raw, self.model, self.fps = {},{},None
        self.error = ""
        self.children = {}
        self.tracking_input = False
        self.box_follow = self.box_input = False
        self.arc_follow = self.arc_input = False
        self.selection_revision = self.running_revision = 0
        self.track_id = None
        self.last_launch = {}
        self.progress = {}
        self.unavailable = {kind: unavailable_modes(CAMERA,kind) for kind in DETECTORS}
        # A service update may resume an existing non-moving preview for its viewers.
        initial_view = os.environ.get("LIGHTING_INITIAL_VIEW")
        if initial_view in ("live","detect") and initial_view not in self.unavailable[self.target]:
            self.mode = initial_view
        self.lock = threading.Lock()
        self.quit = threading.Event()
        self.thread = threading.Thread(target=self.run,name="camera-monitor",daemon=True)
        self.thread.start()

    def require_mode(self, mode, target=None):
        if mode not in MODES: raise ValueError("无效的相机模式")
        kind = self.target if target is None else target
        if kind not in DETECTORS: raise ValueError("请选择人体或人脸")
        if mode in self.unavailable[kind]: raise ValueError(self.unavailable[kind][mode])

    def change(self, mode, target=None):
        self.require_mode(mode,target)
        with self.lock:
            kind = self.target if target is None else target
            if (mode,kind) != (self.mode,self.target):
                self.track_id = None
                self.generation += 1
                self.since = time.monotonic()
                self.model, self.fps = {},None
            self.mode, self.target = mode,kind
            if mode == "off": self.raw = {}
            if mode not in ("detect","follow"): self.model, self.fps = {},None
            self.error = ""

    def apply_person_percent(self, percent, path, detector_percent=DEFAULT_DETECTOR_PERCENT):
        with self.lock:
            os.replace(path,PERSON_SETTING)
            self.detector_percent, self.person_percent = detector_percent, percent
            if self.target=="person":
                self.generation += 1
                self.since = time.monotonic()
                self.model = {}
                self.fps = None

    def select_person(self, selection):
        if selection not in ("highest","locked"):
            raise ValueError("无效的选人模式")
        with self.lock:
            self.selection = selection
            self.selection_revision += 1
            self.generation += 1
            self.since = time.monotonic()
            self.track_id = None
            self.model,self.fps = {},None

    def set_box_follow(self, enabled, *, arc=False, orbit=False):
        with self.lock:
            arc = enabled and arc
            orbit = enabled and orbit and not arc
            if (self.box_follow,self.arc_follow,self.orbit_follow) != (enabled,arc,orbit) and self.mode=="follow" and self.target=="person":
                self.track_id = None
                self.generation += 1
                self.since = time.monotonic()
                self.model, self.fps = {}, None
            self.box_follow = enabled
            self.arc_follow = arc
            self.orbit_follow = orbit

    def service(self, name, wanted):
        child = self.children.get(name)
        if child is not None and child.poll() is not None:
            self.children.pop(name)
            self.progress.pop(name, None)
            child = None
        if not wanted:
            if child is not None:
                self.stop_child(name)
                self.last_launch.pop(name,None)
            return {}, ""
        raw = name == "preview"
        try:
            data = camera_json(PORTS[name])
        except (OSError, ValueError):
            data = {}
        now = time.monotonic()
        if child is None:
            if data:
                # A separately started preview belongs to its original owner.
                capture = data.get("capture_monotonic" if raw else "capture")
                fresh = isinstance(capture,(int,float)) and 0<=now-capture<2
                return data, "" if fresh else "外部视觉服务尚未提供新帧"
            if now-self.last_launch.get(name,-100) < RETRY_SECONDS:
                return {}, "等待重新启动相机" if raw else "等待重新启动识别"
            self.last_launch[name] = now
            env = dict(os.environ,OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1")
            runtime = Path("/run/user")/str(os.getuid())
            if runtime.is_dir():
                env["LIGHTING_FRAME_PATH"] = str(runtime/"lighting-camera.bgr")
            if name == "person_preview":
                env["LIGHTING_PERSON_CONFIDENCE_FILE"] = str(PERSON_SETTING)
                env["LIGHTING_LOCK_PERSON"] = "1" if self.selection=="locked" else "0"
            env["PYTHONPATH"] = str(CAMERA/"pose-deps")+os.pathsep+env.get("PYTHONPATH","")
            script = "preview" if raw else "person_preview"
            arguments = ["--target","face","--port",str(FACE)] if name == "face_preview" else []
            if name == "person_preview" and getattr(self,"tracking_input",False):
                arguments = ["--tracking"]
                if self.box_input:
                    arguments.append("--boxes-only")
                if self.arc_input:
                    arguments.append("--arc")
                elif self.orbit_input:
                    arguments.append("--orbit")
            self.children[name] = subprocess.Popen(["/usr/bin/python3","-u",str(CAMERA/(script+".py")),*arguments],
                    cwd=CAMERA,env=env,stdin=subprocess.DEVNULL,start_new_session=True)
            self.progress[name] = (None, 0., now)
            return {}, ""
        prev_seq, prev_capture, advanced = self.progress[name]
        seq = data.get("frame" if raw else "sequence")
        capture = data.get("capture_monotonic" if raw else "capture")
        if (isinstance(seq,int) and isinstance(capture,(int,float)) and 0<=now-capture<2
                and seq!=prev_seq and capture>prev_capture):
            self.progress[name] = (seq,capture,now)
        elif now-advanced >= (STARTUP_GRACE[name] if prev_seq is None else STALL_SECONDS[name]):
            self.stop_child(name)
            self.last_launch[name] = now
            return {}, "采集卡帧，等待重启" if raw else "识别卡帧，等待重启"
        return data, ""

    def stop_child(self,name):
        child = self.children.get(name)
        if child is None: return
        try:
            os.killpg(child.pid,signal.SIGTERM)
            child.wait(timeout=2)
        except subprocess.TimeoutExpired:
            try: os.killpg(child.pid,signal.SIGKILL)
            except ProcessLookupError: pass
            child.wait(timeout=1)
        except ProcessLookupError:
            pass
        # Keep the handle if even SIGKILL timed out. A later poll can reap it
        # without launching a second owner of the same camera.
        self.children.pop(name,None)
        self.progress.pop(name,None)

    def run(self):
        previous = None
        raw_until = 0.
        raw_status = ({}, "")
        raw_generation = None
        while not self.quit.is_set():
            with self.lock:
                mode, target, generation = self.mode, self.target, self.generation
                revision = self.selection_revision
                boxes = self.box_follow and mode=="follow" and target=="person"
                arc = boxes and self.arc_follow
                orbit = boxes and self.orbit_follow
            detector = mode in ("detect","follow")
            tracking = mode == "follow" and target == "person"
            error = ""
            raw, model = {},{}
            try:
                if generation != raw_generation or time.monotonic() >= raw_until:
                    raw_status = self.service("preview",mode!="off")
                    raw_until = time.monotonic()+.25
                    raw_generation = generation
                raw, raw_error = raw_status
                wanted = DETECTORS[target] if detector else None
                if (tracking,boxes,arc,orbit,revision) != (self.tracking_input,self.box_input,self.arc_input,self.orbit_input,self.running_revision):
                    if "person_preview" in self.children:
                        self.service("person_preview",False)
                        self.last_launch.pop("person_preview",None)
                    self.tracking_input = tracking
                    self.box_input = boxes
                    self.arc_input = arc
                    self.orbit_input = orbit
                    self.running_revision = revision
                for name in DETECTORS.values():
                    if name != wanted: self.service(name,False)
                model, model_error = self.service(wanted,True) if wanted else ({},"")
                if model and model.get("target","person") != target:
                    model, model_error = {}, "视觉服务返回了不同的识别目标"
                if model and arc and (model.get("detector_size"), model.get("detector_height")) != (416,256):
                    model, model_error = {}, "等待圆弧专用的 416 × 256 人体检测"
                if model and orbit and (not model.get("boxes_only") or
                                        (model.get("detector_size"),model.get("detector_height"))!=(288,192)):
                    model, model_error = {}, "等待绕行专用的 288 × 192 人体检测"
                error = raw_error or model_error
            except (OSError,ValueError,subprocess.SubprocessError) as exc:
                error = "等待摄像机或识别模型：" + str(exc)
            now = time.monotonic()
            with self.lock:
                if generation == self.generation:
                    capture = model.get("capture")
                    if type(capture) not in (float,int) or not self.since <= capture <= now:
                        model = {}
                    if model and target=="person":
                        if model.get("selection","highest") != self.selection:
                            model,error = {},"等待选人策略更新"
                        elif self.selection=="locked":
                            track = model.get("track_id")
                            if not track or self.track_id not in (None,track):
                                model,error = {},"识别进程已变化，请重新选人"
                            else:
                                self.track_id = track
                    self.raw, self.model, self.error = raw,model,error
                    if model.get("fresh"):
                        count = model.get("frames",0)
                        if previous is None or previous[1]>count or previous[2]!=generation:
                            previous = now,count,generation
                            self.fps = None
                        elif now-previous[0]>=1.5:
                            self.fps = round((count-previous[1])/(now-previous[0]),1)
                            previous = now,count,generation
                    else:
                        previous, self.fps = None,None
            self.quit.wait(.04 if tracking else .14 if detector else .35)
        for key in list(self.children): self.stop_child(key)

    def observation(self):
        with self.lock:
            result = self.model.copy()
            if result and self.target=="person":
                result["person_percent"] = self.person_percent
                result["detector_percent"] = self.detector_percent
            return result

    def state(self, *, recording=False):
        with self.lock:
            now = time.monotonic()
            stamp = self.raw.get("capture_monotonic",0)
            raw_on = self.mode!="off" and 0<=now-stamp<2
            model_on = self.mode in ("detect","follow") and self.model.get("fresh",False) and 0<=now-self.model.get("capture",0)<1.5
            result = dict(mode=self.mode,target=self.target,live=raw_on,model_live=model_on,fps=self.raw.get("fps") if raw_on else None,
                        raw_age_ms=round((now-stamp)*1000) if raw_on else None,
                        focus=self.raw.get("focus") if raw_on else None, detect_fps=self.fps if model_on else None,
                        people=len(self.model.get("people",[])) if model_on and self.target=="person" else None,
                        faces=len(self.model.get("faces",[])) if model_on and self.target=="face" else None,
                        inference_ms=self.model.get("inference_ms") if model_on else None,
                        detector_size=self.model.get("detector_size") if model_on else None,
                        frame_age_ms=round((now-self.model["capture"])*1000) if model_on else None,
                        error=self.error,unavailable=self.unavailable[self.target],
                        target_errors={k:v["detect"] for k,v in self.unavailable.items() if "detect" in v})
            result["person_percent"] = self.person_percent
            result["detector_percent"] = self.detector_percent
            result["selection"] = self.selection
            if model_on:
                result.update({k:self.model.get(k) for k in ("track_state","frame_transport","fetch_ms","result_age_ms",
                                                           "detector_height","arc_crop","arc_box_check","raw_box_height_px")})
            if model_on and self.target=="person":
                top = primary_person(self.model.get("people"),self.detector_percent)
                result["best_person_score"] = self.model.get("best_person_score",top["score"] if top else None)
                result["background_rejected"] = self.model.get("background_rejected",0)
                result["candidate_score"] = top["score"] if top else None
                subject = selected_person(dict(self.model,person_percent=self.person_percent))
                result["selected_score"] = subject["score"] if subject else None
                result["boxes_only"] = self.model.get("boxes_only",False)
            if recording and model_on:
                result.update({key:self.model.get(key) for key in ("sequence","capture","width","height")})
                objects = self.model.get("faces" if self.target=="face" else "people", [])
                obj = subject if self.target=="person" else objects[0] if len(objects)==1 else None
                if (obj and self.target=="person" and self.selection=="highest" and
                        sum(p.get("score")==obj["score"] for p in objects if isinstance(p,dict))>1):
                    obj = None  # No unique winner to attribute in an offline recording.
                if obj:
                    result.update({key:obj.get(key) for key in ("box","score","pitch_anchor_y")})
            return result

    def stream_port(self):
        with self.lock:
            if self.mode=="off": return None
            return RAW if self.mode=="live" else PORTS[DETECTORS[self.target]]

    def focus(self):
        if self.mode=="off": raise ValueError("请先打开相机")
        req = Request(f"http://127.0.0.1:{RAW}/focus",data=b"",headers={"Origin":f"http://127.0.0.1:{RAW}"})
        with urlopen(req,timeout=.5) as response: response.read()

    def close(self):
        self.quit.set()
        self.thread.join(timeout=7)
