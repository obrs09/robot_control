"""LAN web console and version-one JSON control API for the lighting robot."""
import hashlib
import hmac
import ipaddress
import json
import logging
import os
import secrets
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from http.cookies import SimpleCookie, CookieError
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import quote, urlsplit
from urllib.request import urlopen
from uuid import UUID

from vision import CAMERA
sys.path.insert(0,str(CAMERA))
from control import Busy, Control, StopUnconfirmed
from arc_detour import plan_detour
from output_worker import OutputFault
from recording import RecordingConflict

HERE = Path(__file__).resolve().parent
CONFIG = Path.home()/".config/lighting-console"
KEYFILE = CONFIG/"access.key"
PORT = int(os.environ.get("LIGHTING_PORT",8780))
SESSION_AGE = 30*86400
LOG = logging.getLogger("lighting")
FIELD_IP = "192.168.50.1"
FIELD_SUBNET = ipaddress.IPv4Network("192.168.50.0/24")
FIELD_UUID = "4b893858-5b33-4e71-9350-7d4371abfa20"
HOME_IP = "192.168.0.5"
HOME_PROFILE = CONFIG/"home-wifi.uuid"


class FieldNetwork:
    """Only grant direct access on the expected local address and active Wi-Fi profile."""
    address, subnet, prefix = FIELD_IP, FIELD_SUBNET, "field:"

    def __init__(self):
        self.lock = threading.Lock()
        self.active = False
        self.check_after = 0.

    def is_active(self):
        profiles = subprocess.check_output(
            ["/usr/bin/nmcli","-t","-f","UUID,DEVICE","connection","show","--active"],
            text=True, timeout=1, stderr=subprocess.DEVNULL)
        return FIELD_UUID+":wlan0" in profiles.splitlines()

    def identity(self, local, peer, headers):
        if local[0] != self.address or ipaddress.ip_address(peer) not in self.subnet:
            return None
        authority = f"{self.address}:{local[1]}"
        if headers.get("Host") != authority or headers.get("Origin") not in (None, "http://"+authority):
            return None
        if headers.get("Sec-Fetch-Site") == "cross-site":
            return None
        with self.lock:
            if time.monotonic() >= self.check_after:
                try:
                    self.active = self.is_active()
                except (OSError, ValueError, subprocess.SubprocessError):
                    self.active = False
                self.check_after = time.monotonic()+2.
            return self.prefix+peer if self.active else None


class HomeNetwork(FieldNetwork):
    address, subnet, prefix = HOME_IP, ipaddress.IPv4Network("192.168.0.0/24"), "home:"

    def is_active(self):
        # Pin the saved profile, never trust a matching SSID or private subnet alone.
        profile = str(UUID(HOME_PROFILE.read_text().strip()))
        if profile == FIELD_UUID:
            return False
        rows = subprocess.check_output(
            ["/usr/bin/nmcli", "-t", "-f", "GENERAL.CON-UUID,IP4.ADDRESS", "device", "show", "wlan0"],
            text=True, timeout=.5, stderr=subprocess.DEVNULL).splitlines()
        return ("GENERAL.CON-UUID:"+profile in rows and
                any(row.startswith("IP4.ADDRESS[") and row.partition(":")[2] == HOME_IP+"/24" for row in rows))


class Pairing:
    def __init__(self):
        CONFIG.mkdir(mode=0o700,parents=True,exist_ok=True)
        if not KEYFILE.exists():
            with KEYFILE.open("x") as out: out.write(secrets.token_hex(32))
        KEYFILE.chmod(0o600)
        self.key = KEYFILE.read_text().strip().encode()
        self.codes = {}
        self.failures = {}
        self.lock = threading.Lock()

    def issue(self):
        with self.lock:
            now = time.monotonic()
            self.codes = {k:t for k,t in self.codes.items() if t>now}
            code = f"{secrets.randbelow(100000000):08d}"
            self.codes[code] = now+120
            return {"code":code,"seconds":120}

    def sign(self, data):
        return hmac.new(self.key,data.encode(),hashlib.sha256).hexdigest()

    def redeem(self, address, code):
        with self.lock:
            now = time.monotonic()
            tries = self.failures.setdefault(address,deque(maxlen=10))
            if len(tries)==10 and now-tries[0]<60:
                raise ValueError("请在一分钟后重新配对")
            if not isinstance(code,str) or self.codes.pop(code,0)<=now:
                tries.append(now)
                raise ValueError("配对码无效或已过期")
            tries.clear()
            data = f"{secrets.token_hex(16)}.{int(time.time())+SESSION_AGE}"
            return data+"."+self.sign(data)

    def identity(self, header):
        try:
            jar = SimpleCookie(header or "")
            token = jar["lighting_session"].value
            device,expires,sig = token.split(".")
            if len(device)==32 and int(expires)>time.time() and hmac.compare_digest(sig,self.sign(device+"."+expires)):
                return device
        except (KeyError, ValueError, CookieError,TypeError):
            pass
        return None


class Handler(BaseHTTPRequestHandler):
    server_version = "LightingConsole/1"
    def log_message(self,*_): pass

    def send(self,status,data,ctype,extras=None):
        self.send_response(status)
        self.send_header("Content-Type",ctype)
        self.send_header("Content-Length",str(len(data)))
        self.send_header("Cache-Control","no-store")
        self.send_header("X-Content-Type-Options","nosniff")
        self.send_header("Referrer-Policy","no-referrer")
        self.send_header("X-Frame-Options","DENY")
        self.send_header("Cross-Origin-Resource-Policy","same-origin")
        for k,v in (extras or {}).items(): self.send_header(k,v)
        self.end_headers()
        self.wfile.write(data)

    def reply(self,status,obj,extras=None):
        self.send(status,json.dumps(obj,ensure_ascii=False,allow_nan=False).encode(),"application/json; charset=utf-8",extras)

    def device(self):
        local = self.connection.getsockname()
        if local[0] == FIELD_IP:
            return self.server.field.identity(local, self.client_address[0], self.headers)
        if local[0] == HOME_IP and self.server.home is not None:
            return self.server.home.identity(local, self.client_address[0], self.headers)
        return self.server.pairing.identity(self.headers.get("Cookie"))

    def wifi_only(self):
        address = self.connection.getsockname()[0]
        return address == FIELD_IP or (address == HOME_IP and self.server.home is not None)

    def video(self, path):
        app = self.server.robot
        port = app.vision.stream_port()
        if not port: return self.reply(409,{"error":"摄像机已关闭"})
        sent = False
        try:
            with urlopen(f"http://127.0.0.1:{port}/"+("frame.jpg" if path=="/api/frame.jpg" else "live.mjpg"),timeout=3) as upstream:
                if path=="/api/frame.jpg":
                    return self.send(200,upstream.read(),"image/jpeg")
                self.connection.settimeout(3)
                self.send_response(200)
                self.send_header("Content-Type",upstream.headers["Content-Type"])
                self.send_header("Cache-Control","no-store")
                self.send_header("Cross-Origin-Resource-Policy","same-origin")
                self.end_headers()
                sent = True
                while app.vision.stream_port()==port and not app.quit.is_set():
                    chunk = upstream.read1(32768)
                    if not chunk: break
                    self.wfile.write(chunk)
        except (OSError,ValueError):
            if not sent: self.reply(503,{"error":"正在等待摄像机画面"})

    def recordings(self, path):
        recorder = self.server.robot.recorder
        try:
            if path == "/api/recordings":
                return self.reply(200, {"files":recorder.history()})
            file, length, item = recorder.download(path.removeprefix("/api/recordings/"))
            source = file.open("rb")
        except FileNotFoundError:
            return self.reply(404, {"error":"没有找到这次实验"})
        except RecordingConflict as exc:
            return self.reply(409, {"error":str(exc)})
        except OSError:
            return self.reply(503, {"error":"无法读取实验目录"})
        with source:
            suffix = "-partial.csv" if item["partial"] else ".csv"
            download = quote(item["name"]+"_"+item["id"]+suffix)
            self.connection.settimeout(5)
            self.send_response(200)
            self.send_header("Content-Type", "text/csv; charset=utf-8")
            self.send_header("Content-Disposition", f"attachment; filename=\"{item['id']}{suffix}\"; filename*=UTF-8''{download}")
            self.send_header("Content-Length", str(length))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Cross-Origin-Resource-Policy", "same-origin")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            while length:
                chunk = source.read(min(length, 65536))
                if not chunk:
                    break
                self.wfile.write(chunk)
                length -= len(chunk)

    def change_recording(self, route, data):
        # Recording uses viewing access. It never claims or renews a motion lease.
        try:
            recorder = self.server.robot.recorder
            if route == "/api/recordings/start":
                status = recorder.start(data.get("name",""), data.get("speed"))
            else:
                status = recorder.action(data.get("id"), mark=route=="/api/recordings/mark")
        except RecordingConflict as exc:
            return self.reply(409, {"error":str(exc)})
        except ValueError as exc:
            return self.reply(400, {"error":str(exc)})
        except Exception:
            LOG.exception("Recording request failed")
            return self.reply(503, {"error":"实验记录暂不可用"})
        return self.reply(200, status)

    def do_GET(self):
        try:
            path = urlsplit(self.path).path
            assets = {"/":"index.html","/app.js":"app.js","/style.css":"style.css","/icon.svg":"icon.svg"}
            if path in assets:
                name = assets[path]
                kinds = {".js":"text/javascript",".html":"text/html",".css":"text/css",".svg":"image/svg+xml"}
                return self.send(200,(HERE/"web"/name).read_bytes(),kinds[Path(name).suffix]+"; charset=utf-8")
            identity = self.device()
            if not identity and self.wifi_only():
                return self.reply(403,{"error":"请连接对应的 Wi-Fi 并使用驾驶台的本机地址"})
            if not identity: return self.reply(401,{"error":"需要配对"})
            if path=="/api/recordings" or path.startswith("/api/recordings/"):
                return self.recordings(path)
            if path=="/api/state":
                snapshot = self.server.robot.snapshot(identity)
                snapshot["access"] = {"field":"hotspot","home":"home"}.get(identity.partition(":")[0], "paired")
                return self.reply(200,snapshot)
            if path in ("/api/video","/api/frame.jpg"): return self.video(path)
            self.reply(404,{"error":"未知地址"})
        except (BrokenPipeError,ConnectionResetError,TimeoutError):
            pass

    def do_POST(self):
        try:
            host,origin = self.headers.get("Host",""),self.headers.get("Origin")
            if origin is not None and origin!="http://"+host:
                return self.reply(403,{"error":"请从机器人控制台操作"})
            if self.headers.get_content_type()!="application/json":
                return self.reply(415,{"error":"需要 JSON"})
            length = int(self.headers.get("Content-Length","0"))
            if not 0<length<=4096: return self.reply(400,{"error":"请求大小有误"})
            self.connection.settimeout(3)
            data = json.loads(self.rfile.read(length))
            if not isinstance(data,dict): raise ValueError("需要 JSON 对象")
            route = urlsplit(self.path).path
            pairing,robot = self.server.pairing,self.server.robot
            identity = self.device()
            if self.wifi_only():
                if not identity: return self.reply(403,{"error":"请连接对应的 Wi-Fi 并使用驾驶台的本机地址"})
                if route=="/api/pair": return self.reply(200,{"ok":True})
                if route=="/api/pair-code": return self.reply(403,{"error":"当前 Wi-Fi 可直接进入驾驶台"})
            if route=="/api/pair":
                session = pairing.redeem(self.client_address[0],data.get("code"))
                return self.reply(200,{"ok":True},{"Set-Cookie":f"lighting_session={session}; HttpOnly; SameSite=Strict; Path=/; Max-Age={SESSION_AGE}"})
            if route=="/api/pair-code":
                admin = self.client_address[0]=="127.0.0.1" and hmac.compare_digest(
                    self.headers.get("Authorization","").encode(),b"Bearer "+pairing.key)
                if identity or admin: return self.reply(200,pairing.issue())
            if not identity: return self.reply(401,{"error":"需要配对"})
            if route=="/api/arc-preview":
                plan = plan_detour(data.get("radius_m"), data.get("detour"))
                return self.reply(200, plan.describe())
            if route in ("/api/recordings/start","/api/recordings/mark","/api/recordings/stop"):
                return self.change_recording(route, data)
            if route=="/api/lease": return self.reply(200,{"lease":robot.claim(identity)})
            if route=="/api/heartbeat": robot.heartbeat(identity,data)
            elif route=="/api/release": robot.release(identity,data)
            elif route=="/api/stop": robot.halt()
            elif route=="/api/command":
                if (data.get("action") in ("orbit_prepare","orbit_tick") and
                        self.client_address[0] != self.connection.getsockname()[0]):
                    return self.reply(403,{"error":"绕行试验仅限本机程序"})
                robot.act(identity,data)
            else: return self.reply(404,{"error":"未知地址"})
            self.reply(200,{"ok":True})
        except (StopUnconfirmed,OutputFault) as exc: self.reply(503,{"error":str(exc)})
        except Busy as exc: self.reply(409,{"error":str(exc)})
        except (ValueError,TypeError) as exc: self.reply(400,{"error":str(exc)})
        except (BrokenPipeError,ConnectionResetError,TimeoutError): pass
        except Exception as exc:
            LOG.exception("Command failed")
            # No output from a partially-applied request may be left active.
            try: self.server.robot.halt()
            except StopUnconfirmed as stopping:
                return self.reply(503,{"error":str(stopping)})
            self.reply(503,{"error":f"设备未就绪：{exc}"})


def main():
    os.umask(0o077)
    logging.basicConfig(level=logging.INFO)
    http = ThreadingHTTPServer((os.environ.get("LIGHTING_BIND","0.0.0.0"),PORT),Handler)
    http.home = HomeNetwork() if HOME_PROFILE.is_file() else None
    http.field, http.pairing, http.robot = FieldNetwork(),Pairing(),Control()
    def shutdown(*args):
        threading.Thread(target=http.shutdown,daemon=True).start()
    signal.signal(signal.SIGTERM,shutdown)
    signal.signal(signal.SIGINT,shutdown)
    try: http.serve_forever(poll_interval=.2)
    finally:
        http.robot.close()
        http.server_close()


if __name__=="__main__": main()
