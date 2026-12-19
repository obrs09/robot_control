"""Local CSI preview for the IMX708 Wide on the Roomba's Raspberry Pi 4."""

import fcntl
import json
import os
import re
import signal
import statistics
import struct
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np
from v4l2_frames import RawCapture
from latest_frame import FrameWriter


WIDTH, HEIGHT = 2304, 1296
PORT = 8765
HERE = Path(__file__).resolve().parent
ready = threading.Condition()
refocus = threading.Event()
shutdown = threading.Event()
status = {"frame": 0, "fps": 0, "focus": "等待画面", "position": None}
latest_image = jpeg = None
encoding = threading.Lock()
shared = FrameWriter(os.environ["LIGHTING_FRAME_PATH"]) if os.environ.get("LIGHTING_FRAME_PATH") else None


def run(*args):
    return subprocess.check_output(args, text=True)


def camera_nodes():
    for media in sorted(Path("/dev").glob("media[0-9]*")):
        graph = run("media-ctl", "-d", str(media), "-p")
        if not re.search(r"^driver\s+unicam\s*$", graph, re.MULTILINE):
            continue
        entities = dict(re.findall(r"^- entity \d+: (.+?) \([^\n]+\n[^\n]+\n\s*device node name (\S+)", graph, re.MULTILINE))
        if "imx708_wide" in entities:
            lens = next(name for name in entities if name.startswith("dw9807 "))
            return str(media), entities["imx708_wide"], entities["unicam-image"], entities["unicam-embedded"], entities[lens]
    raise RuntimeError("No Unicam media graph for the IMX708 Wide")


def set_metadata(metadata_node):
    # 64-bit Linux struct v4l2_format: type at 0, aligned union at 8.
    fmt = bytearray(208)
    struct.pack_into("I", fmt, 0, 13)  # V4L2_BUF_TYPE_META_CAPTURE
    with open(metadata_node, "rb+", buffering=0) as node:
        fcntl.ioctl(node, 0xC0D05604, fmt)  # VIDIOC_G_FMT
        struct.pack_into("I", fmt, 12, 28800)
        fcntl.ioctl(node, 0xC0D05605, fmt)  # VIDIOC_S_FMT
        if struct.unpack_from("I", fmt, 12)[0] != 28800:
            raise RuntimeError("CSI metadata format was not accepted")


class Autofocus:
    """Contrast autofocus. Score settled frames at each physical lens position."""

    def __init__(self, lens):
        self.lens = lens
        self.last_scan = 0
        self.best_score = None
        self.changed = 0
        self.scanning = False
        self.signature = None
        self.scan()

    def set_position(self, pos):
        control = bytearray(struct.pack("Ii", 0x009A090A, pos))
        fcntl.ioctl(self.lens, 0xC008561C, control)  # VIDIOC_S_CTRL
        fcntl.ioctl(self.lens, 0xC008561B, control)  # VIDIOC_G_CTRL
        self.pos = struct.unpack("Ii", control)[1]
        if self.pos != pos:
            raise RuntimeError(f"Lens requested {pos}, reported {self.pos}")
        status["position"] = self.pos
        self.settled_at = time.monotonic() + 0.32
        self.samples = []

    def scan(self):
        self.scores = {}
        self.positions = iter([420, 475, 540, 610, 700, 810, 920])
        self.fine = False
        self.scanning = True
        self.changed = 0
        refocus.clear()
        status["focus"] = "自动对焦中"
        self.set_position(next(self.positions))

    def update(self, green, now):
        h, w = green.shape
        roi = green[h//4:3*h//4, w//4:3*w//4].astype(np.float32)
        blurred = cv2.GaussianBlur(roi, (3, 3), 0.8)
        gx = cv2.Sobel(blurred, cv2.CV_32F, 1, 0)
        gy = cv2.Sobel(blurred, cv2.CV_32F, 0, 1)
        useful = (blurred > 69) & (blurred < 968)
        energy = (gx*gx + gy*gy) / np.maximum(blurred-64, 16)
        score = float(np.mean(np.minimum(energy[useful], 5000))) if useful.sum()>100 else 0
        sig = cv2.resize(blurred, (16, 12), interpolation=cv2.INTER_AREA)
        if self.scanning:
            if now < self.settled_at:
                return
            self.samples.append(score)
            if len(self.samples) < 3:
                return
            self.scores[self.pos] = round(statistics.median(self.samples), 3)
            pos = next(self.positions, None)
            if pos is None:
                best = max(self.scores, key=self.scores.get)
                if not self.fine:
                    self.fine = True
                    self.positions = iter(sorted({max(420,min(920,best+d)) for d in (-32,-14,14,32)} - self.scores.keys()))
                    pos = next(self.positions, None)
                if pos is None:
                    self.set_position(best)
                    self.best_score = self.scores[best]
                    self.scanning = False
                    self.last_scan = now
                    self.signature = sig
                    status.update(focus="焦点已选定", sweep=dict(self.scores), selected=best)
                    print("AUTOFOCUS", json.dumps(self.scores), "selected", best, flush=True)
                    return
            self.set_position(pos)
        elif now > self.settled_at:
            scene_change = np.mean(np.abs(sig-self.signature)) / max(15, np.mean(sig)-64)
            changed = score < 0.75*self.best_score or scene_change > 0.43
            self.changed = self.changed+1 if changed else 0
            if refocus.is_set() or (self.changed>=9 and now-self.last_scan>4):
                self.scan()


def encoded_frame():
    """Encode on demand, outside the capture lock, once per requested exposure."""
    global jpeg
    with encoding:
        with ready:
            seq,stamp,image = latest_image
        if jpeg is None or jpeg[:2]!=(seq,stamp):
            ok,data = cv2.imencode(".jpg",image,[cv2.IMWRITE_JPEG_QUALITY,78])
            if not ok:
                raise RuntimeError("JPEG encode failed")
            jpeg = seq,stamp,data.tobytes()
        return jpeg


def capture():
    global latest_image
    cv2.setNumThreads(2)
    media, sensor, video, metadata, lens_node = camera_nodes()
    run("media-ctl","-d",media,"-V",f'"imx708_wide":0 [fmt:SRGGB10_1X10/{WIDTH}x{HEIGHT}]')
    run("v4l2-ctl","-d",video,f"--set-fmt-video=width={WIDTH},height={HEIGHT},pixelformat=RG10")
    set_metadata(metadata)
    # At this sensor mode one line takes 7824 / 585600000 s.
    run("v4l2-ctl","-d",sensor,"--set-ctrl=vertical_blanking=3900,exposure=2300,analogue_gain=400")
    frame_period = (HEIGHT+3900)*7824/585600000
    with open(lens_node,"rb+",buffering=0) as lens, RawCapture(video,WIDTH,HEIGHT,frame_period) as stream:
        focus = Autofocus(lens)
        last = time.monotonic()
        count = 0
        table = None
        while not shutdown.is_set():
            packet = stream.latest()
            if packet is None: continue
            capture_stamp, frame = packet
            raw = np.frombuffer(frame, dtype="<u2").reshape(HEIGHT, stream.stride//2)[:,:WIDTH]
            red, green, blue = raw[::2,::2], raw[::2,1::2], raw[1::2,1::2]
            now = time.monotonic()
            focus.update(green, capture_stamp)
            if table is None or status["frame"]%15==0:
                small = np.maximum(np.stack([c[::12,::12] for c in (blue,green,red)],2).astype(np.float32)-64,0)
                valid = (small.min(2)>5)&(small.max(2)<900)
                means = small[valid].mean(0) if valid.sum()>50 else np.ones(3)
                gains = np.clip(means[1]/means,0.55,2.8)
                white = max(80,np.percentile((small*gains).max(2),97))
                x = np.maximum(np.arange(1024)[:,None]-64,0)*gains/white
                lut = (255*np.clip(np.where(x<0.00313,12.92*x,1.055*x**(1/2.4)-0.055),0,1))
                table = lut if table is None else 0.75*table+0.25*lut
                colors = table.astype(np.uint8)
            bgr = cv2.merge([colors[:,i][plane] for i,plane in enumerate((blue,green,red))])
            image = cv2.flip(bgr,-1)
            if shared is not None:
                try:
                    shared.publish(status["frame"]+1,capture_stamp,image)
                except OSError:
                    shared.close()  # JPEG access remains available.
            count += 1
            if now-last>=1:
                status["fps"] = round(count/(now-last),1)
                count,last = 0,now
            with ready:
                status["frame"] += 1
                status["capture_monotonic"] = capture_stamp
                latest_image = status["frame"],capture_stamp,image
                ready.notify_all()


class Viewer(BaseHTTPRequestHandler):
    def log_message(self,*args):
        pass

    def reply(self, kind, data, headers=()):
        self.send_response(200)
        self.send_header("Content-Type",kind)
        self.send_header("Cache-Control","no-store")
        self.send_header("Content-Length",str(len(data)))
        for name, value in headers:
            self.send_header(name, str(value))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path=="/":
            self.reply("text/html; charset=utf-8",(HERE/"index.html").read_bytes())
        elif self.path=="/status":
            self.reply("application/json",json.dumps(status).encode())
        elif self.path=="/frame.jpg" and latest_image is not None:
            seq,stamp,frame = encoded_frame()
            self.reply("image/jpeg",frame,(("X-Frame-Id", seq), ("X-Capture-Monotonic", stamp)))
        elif self.path=="/live.mjpg":
            self.send_response(200)
            self.send_header("Content-Type","multipart/x-mixed-replace; boundary=pic")
            self.send_header("Cache-Control","no-store")
            self.end_headers()
            last=0
            try:
                while not shutdown.is_set():
                    with ready:
                        if not ready.wait_for(lambda: status["frame"]!=last,5): continue
                    last,_,image = encoded_frame()
                    self.wfile.write(b"--pic\r\nContent-Type: image/jpeg\r\nContent-Length: "+str(len(image)).encode()+b"\r\n\r\n"+image+b"\r\n")
            except (BrokenPipeError,ConnectionResetError):
                pass
        else:
            self.send_error(404)

    def do_POST(self):
        if self.headers.get("Origin")!=f"http://127.0.0.1:{PORT}" or self.path!="/focus":
            self.send_error(403)
            return
        refocus.set()
        self.reply("text/plain",b"OK")


if __name__=="__main__":
    server=ThreadingHTTPServer(("127.0.0.1",PORT),Viewer)
    threading.Thread(target=server.serve_forever,daemon=True).start()
    signal.signal(signal.SIGTERM, lambda *_: shutdown.set())
    try:
        capture()
    finally:
        shutdown.set()
        if shared is not None:
            shared.close()
        server.shutdown()
        server.server_close()
