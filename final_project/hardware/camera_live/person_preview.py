"""Show the project's YOLOX-Nano detections from the live IMX708 on localhost."""
import json
import math
import os
from pathlib import Path
import signal
import sys
import threading
import time
from collections import deque
from statistics import median
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.request import urlopen

import cv2
import numpy as np
from latest_frame import read_frame
from person_track import SubjectTrack


HERE = Path(__file__).resolve().parent
STAGE = "stage_08a_person_detection"
for path in (HERE.parent.parent / STAGE, Path.home() / "lighting_robot_pi/vision" / STAGE):
    if (path / "lighting_person_detection").is_dir():
        sys.path.insert(0, str(path))
        break


FRAME_URL = "http://127.0.0.1:8765/frame.jpg"
PORT = 8766
MOTION_FILE = Path("/run/user") / str(os.getuid()) / "waveshare-pan-view.json"
changed = threading.Condition()
stop = threading.Event()
latest = dict(sequence=0, frames=0, with_person=0)
picture = None
pending_picture = None


def camera_frame():
    """Compatibility entry point for the standalone gimbal trial."""
    return fetch_frame(None,shared=False)[:3]


def fetch_frame(previous, shared=True):
    path = os.environ.get("LIGHTING_FRAME_PATH")
    if path and shared:
        try:
            return (*read_frame(path,previous),"shared")
        except BlockingIOError:
            return None,None,None,"busy"
        except (OSError,ValueError):
            pass
    with urlopen(FRAME_URL, timeout=3) as response:
        seq = int(response.headers["X-Frame-Id"])
        stamp = float(response.headers["X-Capture-Monotonic"])
        image = cv2.imdecode(np.frombuffer(response.read(), np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError("Invalid camera frame")
    return seq, stamp, image, "jpeg"


def person_thresholds():
    path = os.environ.get("LIGHTING_PERSON_CONFIDENCE_FILE")
    if path:
        try:
            value = json.loads(Path(path).read_text())
            detector, person = 30, value
            if isinstance(value,dict):
                detector, person = value.get("detector_percent"), value.get("person_percent")
            if type(detector) is int and type(person) is int and 1 <= detector <= person <= 100:
                return detector, person
        except (OSError,ValueError):
            pass
    return 30, 45


def filter_background(people, shape, stamp=None, previous=None):
    """Reject broad, almost full-height side boxes before either selection policy."""
    h,w = shape[:2]
    def side_box(p):
        left,top,right,bottom = p["box"]
        return bottom-top >= .90*h and min(left,w-right) <= .10*w

    def wide(p):
        left,top,right,bottom = p["box"]
        return right-left >= .60*(bottom-top)

    rejected = [p for p in people if side_box(p) and wide(p)]
    if not rejected:
        return people

    # A person walking out of the frame can briefly fill three edges. Keep
    # only a new, high-scoring, clipped detection overlapping the previous
    # narrow subject. A broad box cannot grant the next frame this exception.
    if len(people)==1 and previous is not None and stamp is not None:
        when,prior = previous
        current = people[0]
        l,t,r,b = current["box"]
        if (0 < stamp-when <= .5 and min(l,w-r) <= 2 and not wide(prior)
                and min(prior["score"],current["score"]) >= .80):
            x0,y0,x1,y1 = prior["box"]
            shared = max(0,min(x1,r)-max(x0,l))*max(0,min(y1,b)-max(y0,t))
            union = (r-l)*(b-t)+(x1-x0)*(y1-y0)-shared
            if union > 0 and shared >= .40*union:
                return people

    def fragment(p):
        # At 416 the same background sometimes produces a second, narrower
        # clipped box. Preserve independent people and higher-scoring boxes.
        l,t,r,b = p["box"]
        if min(l,w-r) > .02*w:
            return False
        for other in rejected:
            if p["score"] >= other["score"]:
                continue
            x0,y0,x1,y1 = other["box"]
            shared = max(0,min(x1,r)-max(x0,l))*max(0,min(y1,b)-max(y0,t))
            if shared >= .80*(r-l)*(b-t):
                return True
        return False

    return [p for p in people if not (side_box(p) and (wide(p) or fragment(p)))]


def locate_primary(pose, image, people, percent=45):
    # Use the same stable maximum as the console, including when scores tie.
    primary = max((p for p in people if math.isfinite(p["score"]) and percent/100 <= p["score"] <= 1),
                  key=lambda p: p["score"], default=None)
    if primary is not None:
        if pose is not None:
            pose.locate(image, primary)
        primary["selected"] = True
    return primary


def preview_loop():
    """A slow JPEG client never delays the next detection."""
    global pending_picture,picture
    while not stop.is_set():
        with changed:
            changed.wait_for(lambda: pending_picture is not None or stop.is_set(),.5)
            item,pending_picture = pending_picture,None
        if item is None:
            continue
        seq,image,people,kind = item
        annotate(image,people,kind)
        ok,encoded = cv2.imencode(".jpg",image,[cv2.IMWRITE_JPEG_QUALITY,80])
        if ok:
            with changed:
                picture = seq,encoded.tobytes()
                changed.notify_all()


def annotate(image, people, kind="person"):
    height, width = image.shape[:2]
    cv2.drawMarker(image, (width//2, height//2), (255,255,255), cv2.MARKER_CROSS, 35, 2)
    for person in people:
        x0, y0, x1, y1 = np.rint(person["box"]).astype(int)
        fraction = .5 if kind == "face" else .4
        anchor = (int((x0+x1)/2), int(person.get("pitch_anchor_y",y0+fraction*(y1-y0))))
        color = (89,231,126) if kind=="face" or person.get("selected") else (170,170,170)
        cv2.rectangle(image, (x0,y0), (x1,y1), color, 3)
        cv2.circle(image, anchor, 7, color, -1)
        origin = (max(2,x0+5), max(24,y0+25))
        label = f'{kind} {person["score"]:.2f}'
        cv2.putText(image, label, origin, cv2.FONT_HERSHEY_SIMPLEX, .68, (0,0,0), 4, cv2.LINE_AA)
        cv2.putText(image, label, origin, cv2.FONT_HERSHEY_SIMPLEX, .68, color, 2, cv2.LINE_AA)
    state = motion_state()
    if state:
        phase = state["phase"] if state["active"] else "STOPPED"
        label = f'PAN CMD {state["relative"]:+.1f} deg   |   {phase}'
        if "pitch_deg" in state:
            pitch = state["pitch_deg"]
            label += f'   |   {"UP" if pitch < 0 else "DOWN"} {abs(pitch):.0f} deg'
        if state.get("limited"):
            label += f'   |   REQUEST {state["requested_relative"]:+.1f} deg: OUT OF RANGE'
        (tw,th),_ = cv2.getTextSize(label,cv2.FONT_HERSHEY_SIMPLEX,.88,2)
        cv2.rectangle(image,(8,height-55),(tw+30,height-6),(20,24,29),-1)
        cv2.putText(image,label,(18,height-19),cv2.FONT_HERSHEY_SIMPLEX,.88,
                    (235,238,244),2,cv2.LINE_AA)


def motion_state():
    try:
        state = json.loads(MOTION_FILE.read_text())
        if state["active"] and time.monotonic()-state["stamp"]>5:
            return None
        return state
    except (FileNotFoundError,KeyError,ValueError):
        return None


def make_detector(kind, tracking=False, boxes_only=False, *, arc=False, orbit=False):
    if orbit and (arc or kind!="person" or not tracking or not boxes_only):
        raise ValueError("Surveyed orbit requires full-view person boxes")
    if arc and not (kind=="person" and tracking and boxes_only):
        raise ValueError("Arc detection requires person box tracking")
    if kind == "face":
        from face_detector import FaceDetector
        return FaceDetector(), None
    from lighting_person_detection.detector import PersonDetector
    model = HERE / "movenet-lightning-int8.tflite"
    pose = None
    if not boxes_only and model.is_file():
        try:
            from pose_anchor import PitchLandmark
            pose = PitchLandmark(model)
        except (ImportError, OSError, ValueError, RuntimeError, SystemError) as exc:
            print("Pose landmarks unavailable, using box anchor:", exc, flush=True)
    # Only the detector input shrinks. Its boxes are mapped back to the original
    # image before MoveNet, projection and display. Keep the evaluation model intact.
    class TrackingDetector(PersonDetector):
        size = 288
    if orbit:
        # Either 16:9 view occupies 288x162 pixels. No input shape switches.
        class OrbitDetector(TrackingDetector):
            canvas_height = 192
        return OrbitDetector(), None
    if arc:
        # 1152 x 648 becomes 416 x 234. Keep the complete field of view and
        # trim only the bottom padding, aligned to YOLOX's 32-pixel stride.
        class ArcDetector(PersonDetector):
            canvas_height = 256
        # A second network has its own fixed layout. Running the full main
        # pass twice can make the previous observation expire mid-verification.
        class ArcVerifier(PersonDetector):
            size = 256
            canvas_height = 192
        detector = ArcDetector()
        detector.recheck = ArcVerifier()
        return detector, None
    return (TrackingDetector() if tracking else PersonDetector()), pose


class ArcFraming:
    """Choose once, before any observation can be used for locking the centre."""
    CENTRAL = (224,107,704,433)

    def __init__(self):
        self.probes = []
        self.keep_wide = False
        self.region = None

    def prepare(self, image):
        if not self.region:
            return image
        x,y,w,h = self.region
        return image[y:y+h,x:x+w]

    def select(self, image, people, percent):
        if self.region is not None:
            return True
        h,w = image.shape[:2]
        if (w,h)!=(1152,648):
            self.region = ()
            return True
        if len(people)>1:
            self.keep_wide = True
        height = 0
        if len(people)==1:
            l,t,r,b = people[0]["box"]
            x,y,cw,ch = self.CENTRAL
            if min(l-x, t-y, x+cw-r, y+ch-b) < 12:
                self.keep_wide = True
            if people[0]["score"] >= percent/100:
                height = b-t
        self.probes.append(height)
        if len(self.probes)==3:
            # Intermittent full-frame hits on a small seated subject do not
            # predict a usable lock. Keep the wide field for large subjects,
            # multiple detections or a box at risk of being cut by the crop.
            wide = self.keep_wide or median(self.probes)>=.40*h
            self.region = () if wide else self.CENTRAL
        return False

    def original(self, people):
        if not self.region:
            return people
        x,y,w,h = self.region
        return [dict(p,box=[l+x,t+y,r+x,b+y]) for p in people for l,t,r,b in [p["box"]]]


class ArcBoxCheck:
    """Verify a suddenly shortened box on the same exposure, never a cached person."""
    def __init__(self):
        self.heights = deque(maxlen=3)
        self.last = None
        self.mirrored = self.prefer_mirror = False

    def prepare(self, image):
        # Try the orientation that just gave a complete box first. Repeated
        # double inferences can exhaust the 850 ms observation budget.
        self.mirrored = self.prefer_mirror
        return cv2.flip(image,1) if self.mirrored else image

    def original(self, people, width):
        # Undo this exposure's transform, before undoing any central crop.
        if not self.mirrored:
            return people
        return [dict(p,box=[width-r,t,width-l,b]) for p in people for l,t,r,b in [p["box"]]]

    def check(self, detector, image, people, stamp, threshold):
        if self.last is None or not 0 < stamp-self.last <= .85:
            self.heights.clear()
        self.last = stamp
        if len(people) != 1:
            self.heights.clear()
            self.prefer_mirror = False
            return people, "multiple" if people else "missing"
        primary = people[0]
        left, top, right, bottom = primary["box"]
        height = bottom-top
        if len(self.heights)<2 or height >= .80*median(self.heights):
            self.heights.append(height)
            return people, "normal"

        # A box containing only the torso can have a valid detector score.
        # A second pass must independently see the whole person, agree on
        # the top and horizontal span, and never upgrade the primary score.
        reference = median(self.heights)
        # Keep all rows. Centre a 4:3 strip on this exposure's proposed
        # subject, never on a box cached from an earlier exposure.
        h,w = image.shape[:2]
        width = min(w,h*4//3)
        offset = max(0,min(w-width,round((left+right-width)/2)))
        strip = image[:,offset:offset+width]
        candidates = detector.detect(cv2.flip(strip,1), score_threshold=threshold)
        if len(candidates)==1:
            alt = candidates[0]
            x0,y0,x1,y1 = alt["box"]
            if min(x0,y0,width-x1,h-y1)<=2:
                self.prefer_mirror = False
                return [], "unconfirmed"
            x0,x1 = offset+width-x1,offset+width-x0
            common = min(right,x1)-max(left,x0)
            span = max(right,x1)-min(left,x0)
            if (alt["score"] >= max(.55,threshold) and span>0 and common>=.65*span
                    and abs(y0-top) <= .10*reference and .82*reference <= y1-y0 <= 1.18*reference
                    and y1>bottom and height>=.40*reference):
                result = dict(box=[x0,y0,x1,y1],score=min(primary["score"],alt["score"]))
                if filter_background([result],image.shape):
                    self.prefer_mirror = not self.mirrored
                    return [result], "verified"
        self.prefer_mirror = False
        return [], "unconfirmed"


class TrackingInput:
    """Choose the next YOLOX input. Never retain a detection or alter its score."""
    def __init__(self):
        self.size = 288
        self.strong = self.weak = 0
        self.probe_box = self.failed_box = None
        self.stable = 0

    def search(self):
        # If only the smaller input fails, don't keep probing it from the
        # same 288 framing. Losing the target at 288 starts a fresh search.
        self.failed_box = self.probe_box if self.size == 256 else None
        self.probe_box = None
        self.size = 288
        self.strong = self.weak = self.stable = 0

    def observe(self, subject, count, shape, percent):
        if subject is None or count != 1:
            self.search()
            return
        h,w = shape[:2]
        x0,y0,x1,y1 = subject["box"]
        edge = min(x0,y0,w-x1,h-y1)
        height = (y1-y0)/h
        score = subject["score"]
        if edge <= 2 or height < .13 or score < percent/100:
            self.search()
            return
        if self.size == 288:
            # On the Pi a static subject measured 8.697 px at 288 and 7.433 at 256.
            clear = edge > 8
            if self.failed_box is not None:
                shift = max(abs(a-b) for a,b in zip(subject["box"],self.failed_box))
                clear = edge > 12 and shift >= max(12.,.05*(y1-y0))
            strong = clear and height >= .32 and score >= max(.60,percent/100+.05)
            self.strong = self.strong+1 if strong else 0
            if self.strong >= 3:
                self.probe_box = tuple(subject["box"])
                self.failed_box = None
                self.size = 256
                self.weak = 0
            return
        weak = edge <= 5 or height < .28 or score < .55
        self.weak = self.weak+1 if weak else 0
        self.stable = 0 if weak else self.stable+1
        if self.stable >= 3:
            self.probe_box = None
        if self.weak >= 2:
            self.search()


def orbit_view(image, misses):
    # The seated subject can be only 90 px wide in the full 1152 frame.
    # Zoom the central area, checking the whole view again on a miss.
    if image.shape[:2] == (648,1152) and misses%3!=1:
        return image[90:540,176:976], (176,90)
    return image, None


def restore_orbit_boxes(people, offset):
    if not offset:return people
    x,y=offset
    return [dict(p,box=[l+x,t+y,r+x,b+y]) for p in people for l,t,r,b in [p["box"]]]


def detect_loop(kind="person", tracking=False, boxes_only=False, *, arc=False, orbit=False):
    global pending_picture, latest
    detector, pose = make_detector(kind, tracking, boxes_only, arc=arc, orbit=orbit)
    tracker = SubjectTrack() if kind=="person" and os.environ.get("LIGHTING_LOCK_PERSON")=="1" else None
    previous = None
    previous_subject = None
    misses = 0
    sizing = TrackingInput() if kind=="person" and tracking and boxes_only and not (arc or orbit) else None
    verifier = ArcBoxCheck() if arc else None
    framing = ArcFraming() if arc else None
    while not stop.is_set():
        began = time.monotonic()
        try:
            seq, stamp, image, transport = fetch_frame(previous)
        except (OSError, ValueError, TypeError) as error:
            with changed:
                latest = dict(latest, error=str(error))
            stop.wait(.4)
            continue
        if image is None or previous==(seq,stamp):
            stop.wait(.008)
            continue
        if previous and stamp<=previous[1]:
            stop.wait(.008)
            continue
        previous = seq,stamp
        start = time.monotonic()
        if kind == "person":
            detector_pct, person_pct = person_thresholds()
            view = framing.prepare(image) if framing else image
            if orbit:
                view,shift=orbit_view(image,misses)
            if verifier:
                view = verifier.prepare(view)
            if sizing is not None:
                detector.set_size(sizing.size)
            try:
                people = detector.detect(view, score_threshold=detector_pct/100)
            except (cv2.error,IndexError,ValueError):
                if detector.size!=256:
                    raise
                sizing = None  # Unsupported shape: stay on 288 for this process.
                detector.set_size(288)
                people = detector.detect(view, score_threshold=detector_pct/100)
            raw_count = len(people)
            people = filter_background(people,view.shape,stamp,None if framing or orbit else previous_subject)
            if orbit:
                people=restore_orbit_boxes(people,shift)
            rejected = raw_count-len(people)
            raw_height = box_check = None
            if framing and not framing.select(image,people,person_pct):
                continue  # Probe frames must not contribute to the three-frame lock.
            if verifier:
                # Never turn a partial edge box at the crop boundary into
                # a new reference. Stay stopped until the subject is in view.
                if framing.region:
                    h,w = view.shape[:2]
                    if any(min(l,t,w-r,h-b)<=2 for p in people for l,t,r,b in [p["box"]]):
                        people = []
                if len(people)==1:
                    raw_height = (people[0]["box"][3]-people[0]["box"][1])
                people,box_check = verifier.check(detector.recheck,view,people,stamp,detector_pct/100)
                people = framing.original(verifier.original(people,view.shape[1]))
            if tracker is None:
                subject = locate_primary(pose, image, people, person_pct)
            else:
                subject = tracker.select(people,person_pct,stamp)
                if subject is not None:
                    subject["selected"] = True
                    if pose is not None:
                        pose.locate(image,subject)
            previous_subject = (stamp,subject) if subject is not None else None
            if orbit:
                misses=0 if subject is not None else misses+1
            if sizing is not None:
                sizing.observe(subject,len(people),image.shape,person_pct)
        else:
            people = detector.detect(image)
        inference = time.monotonic()-start
        with changed:
            latest = dict(sequence=seq, capture=stamp, inference_ms=round(inference*1000,1),
                          frame_transport=transport, fetch_ms=round((start-began)*1000,1),
                          result_age_ms=round((time.monotonic()-stamp)*1000,1),
                          frames=latest["frames"]+1, with_person=latest["with_person"]+int(kind=="person" and bool(people)),
                          width=image.shape[1], height=image.shape[0], target=kind)
            latest["faces" if kind=="face" else "people"] = people
            if kind == "person":
                latest.update(detector_percent=detector_pct, person_percent=person_pct,
                              background_rejected=rejected,
                              detector_height=detector.input_height,
                              arc_crop=bool(framing.region) if framing else bool(shift) if orbit else None,
                              arc_box_check=box_check,raw_box_height_px=raw_height,
                              best_person_score=detector.best_person_score)
                latest["pose_available"] = pose is not None
                latest["boxes_only"] = boxes_only
                latest["detector_size"] = detector.size
                latest["selection"] = "locked" if tracker else "highest"
                latest["track_state"] = tracker.state if tracker else "highest"
                latest["track_id"] = tracker.id if tracker else None
            pending_picture = seq,image,people,kind
            changed.notify_all()


class Viewer(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def reply(self, kind, data):
        self.send_response(200)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        try:
            if self.path == "/":
                return self.reply("text/html; charset=utf-8", (HERE/"person.html").read_bytes())
            if self.path == "/status":
                with changed:
                    state = dict(latest)
                age = time.monotonic()-state.get("capture", 0)
                state["fresh"] = 0 <= age < 1.5 and "error" not in state
                state["motion"] = motion_state()
                return self.reply("application/json", json.dumps(state).encode())
            if self.path == "/frame.jpg" and picture:
                return self.reply("image/jpeg", picture[1])
            if self.path == "/live.mjpg":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                last = -1
                while not stop.is_set():
                    with changed:
                        if not changed.wait_for(lambda: picture and picture[0] != last, 2):
                            continue
                        last, img = picture
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                     + str(len(img)).encode() + b"\r\n\r\n" + img + b"\r\n")
                return
            self.send_error(404)
        except (BrokenPipeError, ConnectionResetError):
            pass


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--target", choices=("person","face"), default="person")
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--tracking", action="store_true")
    parser.add_argument("--boxes-only", action="store_true")
    parser.add_argument("--arc", action="store_true", help="Fixed full-width camera input for manual orbit")
    parser.add_argument("--orbit", action="store_true", help="Seated subject with wide reacquisition on the surveyed orbit")
    args = parser.parse_args()
    latest["target"] = args.target
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Viewer)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    threading.Thread(target=preview_loop,name="annotated-preview",daemon=True).start()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    try:
        detect_loop(args.target, args.tracking, args.boxes_only, arc=args.arc, orbit=args.orbit)
    finally:
        stop.set()
        server.shutdown()
        server.server_close()
