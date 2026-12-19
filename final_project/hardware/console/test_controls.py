"""Regression checks for loss of input, safety sensors and timed/limited motion. No physical outputs."""
import io
import json
import os
import struct
import sys
import tempfile
import threading
import time
import unittest
from email.message import Message
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest.mock import Mock, patch

source_camera = Path(__file__).resolve().parents[1]/"camera_live"
if source_camera.is_dir():
    os.environ.setdefault("LIGHTING_CAMERA", str(source_camera))
try:
    import lgpio
except ModuleNotFoundError as exc:
    if exc.name != "lgpio":
        raise
    # Workstation tests patch each GPIO interface before constructing any device.
    sys.modules["lgpio"] = ModuleType("lgpio")

from vision import CAMERA
sys.path.insert(0,str(CAMERA))
import numpy as np
import control
import devices
import roomba
from server import FIELD_IP, FIELD_UUID, HOME_IP, FieldNetwork, HomeNetwork, Handler


def frame(fields):
    data = b"".join(bytes([k])+struct.pack(">"+fmt,fields.get(k,0)) for k,fmt in roomba.FIELDS.items())
    packet = bytes([19,len(data)])+data
    return packet+bytes([-sum(packet)%256])


def until(test, seconds=2):
    end = time.monotonic()+seconds
    while time.monotonic()<end:
        if test(): return
        time.sleep(.01)
    raise AssertionError("test device did not reach expected state")


class VirtualPort:
    in_waiting=0

    def __init__(self):
        self.values = {22:14800,35:2,26:2700,25:2650}
        self.events = []
        self.streaming = False
        self.wheels = (0,0)

    def __enter__(self): return self
    def __exit__(self,*args): pass
    def reset_input_buffer(self): pass

    def read(self,n):
        time.sleep(.012)
        return frame(self.values) if self.streaming else b""

    def write(self,data):
        self.events.append(data)
        if data.startswith(bytes([145])):
            self.wheels = struct.unpack(">Bhh",data[:5])[1:]
            self.values[41], self.values[42] = self.wheels
        if data==bytes([131]): self.values[35]=3
        elif data.endswith(bytes([128])): self.values[35]=2
        if data.startswith(roomba.STREAM): self.streaming=True
        return len(data)


class BaseTests(unittest.TestCase):
    def test_frame_recovery(self):
        good=frame({22:14000,23:-135,24:25})
        bad=good[:-1]+bytes([good[-1]^1])
        buf=bytearray(b"\x00"+bad+good[:13])
        self.assertEqual(list(roomba.frames(buf)),[])
        buf.extend(good[13:])
        record,=roomba.frames(buf)
        self.assertEqual((record[22],record[23]),(14000,-135))
        self.assertFalse(buf)

    def test_safe_mode_cliff_and_deadman(self):
        port=VirtualPort()
        with patch("roomba.serial.Serial",return_value=port):
            base=roomba.Roomba()
            try:
                until(lambda:base.snapshot()["online"])
                base.drive("forward",60)
                until(lambda:port.wheels==(60,60))
                self.assertIn(bytes([131]),port.events)
                self.assertNotIn(bytes([132]),port.events)
                port.values[10]=1
                until(lambda:port.wheels==(0,0))
                with self.assertRaises(ValueError): base.drive("forward",60)
                base.drive(None,0)
                port.values[10]=0
                until(lambda:base.snapshot().get("cliff")==[0,0,0,0])
                base.drive("left",50)
                until(lambda:port.wheels==(50,-50))
                until(lambda:port.wheels==(0,0),1)
                with self.assertRaises(ValueError): base.drive("left",50)
                base.drive(None,0)
                port.values[7]=4
                until(lambda:base.snapshot().get("bump")==4)
                with self.assertRaises(ValueError): base.drive("back",50)
            finally: base.close()

    def test_encoder_wrap(self):
        b=roomba.Roomba.__new__(roomba.Roomba)
        b.previous=(65534,65534)
        b.x=b.y=b.heading=b.travel=b.center_travel=0.
        b._odometry({43:3,44:3})
        self.assertAlmostEqual(b.travel,5*roomba.MM_PER_TICK)
        self.assertAlmostEqual(b.x,b.travel)
        self.assertAlmostEqual(b.center_travel,b.travel)


class LiftTests(unittest.TestCase):
    def test_timed_target_and_reversal(self):
        clock=[100.]
        with tempfile.TemporaryDirectory() as td, patch.object(devices,"RUNTIME",Path(td)), \
             patch.object(devices,"lgpio") as gpio,patch.object(devices.time,"monotonic",side_effect=lambda:clock[0]):
            gpio.gpio_read.return_value = 0
            lift=devices.Lift()
            with self.assertRaises(ValueError): lift.go(14)
            lift.zero()
            lift.go(14)
            self.assertEqual(gpio.group_write.call_args.args[-1],1)
            clock[0]+=1.
            lift.tick(clock[0])
            self.assertEqual(lift.state()["mm"],14)
            self.assertEqual(lift.sign,0)
            with self.assertRaises(ValueError): lift.jog(-1)
            clock[0]+=.15
            lift.jog(-1)
            self.assertEqual(gpio.group_write.call_args.args[-1],3)
            clock[0]+=.56
            lift.tick(clock[0])
            self.assertEqual(lift.sign,0)
            self.assertAlmostEqual(lift.position,14-.56*14)
            with self.assertRaises(ValueError): lift.jog(-1)
            lift.stop()
            self.assertAlmostEqual(devices.Lift().position,lift.position)
            lift.jog(-1)
            self.assertIsNone(devices.Lift().position)
            lift.close()

    def test_lamp_endpoints_and_release(self):
        with tempfile.TemporaryDirectory() as td:
            paths=[Path(td)/name for name in ("pan","tilt")]
            for p in paths:
                p.mkdir()
                for attr in ("enable","duty_cycle"): (p/attr).write_text("0")
            with patch.dict(os.environ,XDG_STATE_HOME=td), patch.object(devices,"pwm_channels",return_value=paths):
                lamp=devices.LightHead()
                for axis in (0,1): lamp.reference(axis,0)
                for n,deg in enumerate((-135,60)): lamp.set(n,deg)
                lamp.tick(3.)
                self.assertEqual([(p/"duty_cycle").read_text() for p in paths],["500000","2167000"])
                with self.assertRaises(ValueError): lamp.set(0,136)
                lamp.stop()
                self.assertEqual([(p/"enable").read_text() for p in paths],["0","0"])


class TrackingTests(unittest.TestCase):
    def test_two_axes_and_lost_target(self):
        head=devices.CameraHead()
        board=Mock()
        board.position=head.pos.copy()
        board.limits=np.array([180,105])
        board.enabled=np.array([True,True])
        board.pan_scale=8.3
        board.pan_zero=90
        board.move.side_effect=lambda pos:setattr(board,"position",pos.copy())
        head.board=board
        head.known=[True,True]
        head.controller=devices.ImageCentering(head.layout["tracking_calibration"]["matrix"],board.position)
        head.start_follow()
        initial=head.pos.copy()
        state=dict(fresh=True,width=1152,height=648,people=[dict(box=[730,350,900,630],score=.9)],sequence=1,capture=time.monotonic()-.2)
        head.track(state)
        self.assertFalse(board.move.called)
        state.update(sequence=2,capture=time.monotonic())
        head.track(state)
        self.assertTrue(np.all(head.pos!=initial))
        self.assertTrue(np.all(head.pos>=0) and np.all(head.pos<=board.limits))
        count=board.move.call_count
        state.update(sequence=3,fresh=False)
        head.track(state)
        self.assertEqual((head.tracking,board.move.call_count),("waiting",count))


class FieldAccessTests(unittest.TestCase):
    profile = "5d1631b1-7c2e-49b5-a001-608577934cde"
    home_status = "GENERAL.CON-UUID:"+profile+"\nIP4.ADDRESS[1]:"+HOME_IP+"/24\n"

    def home_request(self, peer="192.168.0.23"):
        h = Handler.__new__(Handler)
        h.connection = Mock()
        h.connection.getsockname.return_value = (HOME_IP,8780)
        h.client_address = (peer,53000)
        h.headers = Message()
        h.headers["Host"] = HOME_IP+":8780"
        h.headers["Content-Type"] = "application/json"
        h.headers["Content-Length"] = "2"
        h.rfile = io.BytesIO(b"{}")
        h.server = SimpleNamespace(home=HomeNetwork(), pairing=Mock(), robot=Mock())
        h.server.robot.snapshot.return_value = {"control":"free"}
        h.reply = Mock()
        h.path = "/api/state"
        return h

    def test_home_direct_open_and_no_pair_codes(self):
        with patch("server.HOME_PROFILE",read_text=Mock(return_value=self.profile)), \
             patch("server.subprocess.check_output",return_value=self.home_status):
            for peer in ("192.168.0.25","192.168.0.33"):
                h = self.home_request(peer)
                h.do_GET()
                h.reply.assert_called_once_with(200,{"control":"free","access":"home"})
                h.server.robot.snapshot.assert_called_once_with("home:"+peer)
                h.server.robot.claim.assert_not_called()
                h.path = "/api/pair-code"
                h.do_POST()
                self.assertEqual(h.reply.call_args.args[0],403)
                self.assertEqual(h.server.pairing.mock_calls,[])
            h = self.home_request()
            h.path = "/api/lease"
            h.do_POST()
            h.server.robot.claim.assert_called_once_with("home:192.168.0.23")

    def test_home_rejects_wrong_network_address_and_cross_site_requests(self):
        with patch("server.HOME_PROFILE",read_text=Mock(return_value=self.profile)), \
             patch("server.subprocess.check_output",return_value=self.home_status) as nm:
            for peer,headers in [("192.168.1.23",{}),("192.168.0.2",{"Host":"example.org"}),
                                 ("192.168.0.3",{"Origin":"http://other.local"}),
                                 ("192.168.0.4",{"Sec-Fetch-Site":"cross-site"})]:
                h = self.home_request(peer)
                for k,v in headers.items():
                    del h.headers[k]
                    h.headers[k]=v
                h.do_GET()
                self.assertEqual(h.reply.call_args.args[0],403)
                self.assertEqual(h.server.robot.mock_calls,[])
            nm.assert_not_called()
            for response in (self.home_status.replace(self.profile,FIELD_UUID),
                             self.home_status.replace(HOME_IP,"192.168.0.9"),"",OSError()):
                nm.side_effect = [response]
                h = self.home_request()
                h.path="/api/lease"
                h.do_POST()
                self.assertEqual(h.reply.call_args.args[0],403)
                self.assertEqual(h.server.robot.mock_calls,[])
                self.assertEqual(h.server.pairing.mock_calls,[])

    def test_unconfigured_home_still_requires_pairing(self):
        h = self.home_request()
        h.server.home = None
        h.server.pairing.identity.return_value = None
        h.do_GET()
        self.assertEqual(h.reply.call_args.args[0],401)
        self.assertEqual(h.server.robot.mock_calls,[])

    def test_fresh_desktop_and_mobile_get_state_without_pairing_on_hotspot(self):
        for agent, peer in (("desktop", "192.168.50.22"), ("mobile", "192.168.50.31")):
            with self.subTest(agent=agent):
                handler = Handler.__new__(Handler)
                handler.connection = Mock()
                handler.connection.getsockname.return_value = (FIELD_IP, 8780)
                handler.client_address = (peer, 53001)
                handler.headers = {"Host": FIELD_IP+":8780", "User-Agent": agent}
                handler.path = "/api/state"
                handler.server = SimpleNamespace(field=FieldNetwork(), pairing=Mock(), robot=Mock())
                handler.server.robot.snapshot.return_value = {"control": "free"}
                handler.reply = Mock()
                with patch("server.subprocess.check_output", return_value=FIELD_UUID+":wlan0"):
                    handler.do_GET()
                handler.reply.assert_called_once_with(200, {"control": "free", "access": "hotspot"})
                handler.server.robot.snapshot.assert_called_once_with("field:"+peer)
                self.assertEqual(handler.server.pairing.mock_calls, [])

    def test_hotspot_membership_and_browser_origin(self):
        network = FieldNetwork()
        local = (FIELD_IP,8780)
        phone = "192.168.50.42"
        headers = {"Host": "192.168.50.1:8780"}
        with patch("server.subprocess.check_output", return_value=FIELD_UUID+":wlan0\n") as active:
            self.assertIsNone(network.identity(("192.168.0.5",8780),phone,headers))
            self.assertIsNone(network.identity(local,"192.168.0.31",headers))
            self.assertIsNone(network.identity(local,phone,{"Host":"other.local:8780"}))
            self.assertIsNone(network.identity(local,phone,dict(headers,Origin="http://other.local")))
            self.assertIsNone(network.identity(local,phone,{**headers,"Sec-Fetch-Site":"cross-site"}))
            active.assert_not_called()
            self.assertEqual(network.identity(local,phone,headers),"field:"+phone)
        network = FieldNetwork()
        with patch("server.subprocess.check_output",return_value="another-uuid:wlan0\n"):
            self.assertIsNone(network.identity(local,phone,headers))


class IsolatedConsole(unittest.TestCase):
    """Start the real control threads; every physical interface is replaced first."""

    def console(self, **devices_by_name):
        for name in ("Roomba", "Lift", "CameraHead", "LightHead", "Ambient", "Vision"):
            device = devices_by_name.get(name, Mock())
            if name == "Vision":
                device.mode = "off"
                device.change.side_effect = lambda mode, v=device: setattr(v, "mode", mode)
            replace = patch.object(control, name, return_value=device)
            replace.start()
            self.addCleanup(replace.stop)
        app = control.Control()
        self.addCleanup(app.close)
        return app

    def virtual_lift(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        gpio = Mock()
        gpio.gpio_read.return_value = 0
        for replace in (patch.object(devices, "RUNTIME", Path(directory.name)),
                        patch.object(devices, "lgpio", gpio)):
            replace.start()
            self.addCleanup(replace.stop)
        return devices.Lift(), gpio

    def virtual_base(self, open_port):
        replace = patch.object(roomba.serial, "Serial", side_effect=open_port)
        replace.start()
        self.addCleanup(replace.stop)
        base = roomba.Roomba()
        self.addCleanup(base.close)
        return base

    @staticmethod
    def post(app, route, data, identity="pc"):
        handler = Handler.__new__(Handler)
        body = json.dumps(data).encode()
        handler.path = "/api/" + route
        handler.headers = Message()
        handler.headers["Content-Type"] = "application/json"
        handler.headers["Content-Length"] = str(len(body))
        handler.rfile = io.BytesIO(body)
        handler.connection = Mock()
        handler.connection.getsockname.return_value = ("127.0.0.1", 8780)
        handler.server = SimpleNamespace(robot=app, pairing=Mock())
        handler.device = lambda: identity
        handler.reply = Mock()
        handler.do_POST()
        return handler.reply.call_args.args[:2]

    def command(self, app, lease, seq, action, **fields):
        return self.post(app, "command", dict(lease=lease, seq=seq, action=action,
                                             stamp=time.monotonic(), **fields))


class LeaseTests(IsolatedConsole):
    def test_exclusive_owner_old_requests_and_disconnect(self):
        app = self.console()
        app.vision.mode="follow"
        token=app.claim("computer")
        with self.assertRaises(control.Busy): app.claim("phone")
        packet=dict(lease=token,seq=1,stamp=time.monotonic(),action="drive",direction="forward",speed=70)
        app.act("computer",packet)
        app.roomba.drive.assert_called_once_with("forward",70)
        with self.assertRaises(control.Busy): app.act("computer",packet)
        with self.assertRaises(control.Busy): app.act("computer",dict(packet,seq=2,stamp=0))
        with self.assertRaises(control.Busy): app.heartbeat("phone",packet)
        with self.assertRaises(ValueError):
            app.act("computer",dict(packet,seq=3,action="head",head="camera",axis="missing"))
        app.vision.change.assert_not_called()
        app.expire(app.last_seen+control.LEASE_SECONDS+.01)
        app.roomba.drive.assert_called_with(None,0)
        for part in (app.lift,app.camera,app.lamp): part.stop.assert_called_once()
        app.vision.change.assert_called_once_with("detect")
        with self.assertRaises(control.Busy): app.act("computer",dict(packet,seq=3))
        self.assertNotEqual(token,app.claim("phone"))


class StopSafetyTests(IsolatedConsole):
    def test_stalled_camera_does_not_delay_lift_deadline_or_other_stop_outputs(self):
        lift, gpio = self.virtual_lift()
        camera = Mock()
        block, entered, resume, off = (threading.Event() for _ in range(4))
        def camera_tick(_dt):
            if block.is_set():
                entered.set()
                resume.wait(4)
        def record_pwm(_chip, _pin, value):
            if value == 0 and lift.sign:
                off.set()
        camera.tick.side_effect = camera_tick
        gpio.group_write.side_effect = record_pwm
        app = self.console(Lift=lift, CameraHead=camera)
        lease = app.claim("pc")
        self.assertEqual(self.command(app, lease, 1, "lift", direction="extend")[0], 200)
        off.clear()  # Ignore the direction setup write before enabling PWM.
        block.set()
        try:
            self.assertTrue(entered.wait(.3))
            on_time = off.wait(max(0., lift.deadline + .15 - time.monotonic()))
            result = []
            stop = threading.Thread(target=lambda: result.append(self.post(app, "stop", {})))
            stop.start()
            try:
                stop.join(.75)
                self.assertTrue(on_time, "lift PWM stayed on past the jog deadline plus 150 ms")
                self.assertEqual(gpio.group_write.call_args.args[-1], 0)
                self.assertFalse(stop.is_alive(), "HTTP stop waited for the jammed camera")
                self.assertEqual(result[0][0], 503, "a blocked output cannot be confirmed off")
                app.roomba.drive.assert_any_call(None, 0)
                app.lamp.stop.assert_called()
                self.assertNotEqual(self.post(app, "lease", {}, "phone")[0], 200)
            finally:
                resume.set()
                stop.join(2)
        finally:
            resume.set()

    def test_failed_pwm_axis_is_visible_and_blocks_handoff_until_verified(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        paths = [Path(directory.name)/axis for axis in ("pan", "tilt")]
        for path in paths:
            path.mkdir()
            (path/"enable").write_text("1")
        with patch.object(devices, "pwm_channels", return_value=paths):
            lamp = devices.LightHead()
        lamp.enabled = [True, True]
        app = self.console(LightHead=lamp)
        app.claim("pc")
        original_write = Path.write_text
        def fail_pan(path, data, *args, **kwargs):
            if path == paths[0]/"enable":
                raise OSError("injected pan PWM fault")
            return original_write(path, data, *args, **kwargs)
        with patch.object(Path, "write_text", fail_pan):
            status, _ = self.post(app, "stop", {}, "observer")
            self.assertEqual((paths[1]/"enable").read_text(), "0",
                             "the healthy axis never received its stop")
            self.assertEqual(status, 503)
            self.assertIn("injected pan PWM fault", app.snapshot("pc")["notice"])
            self.assertNotEqual(self.post(app, "lease", {}, "phone")[0], 200)
        until(lambda: (paths[0]/"enable").read_text() == "0")
        self.assertEqual(self.post(app, "stop", {})[0], 200)
        self.assertEqual(self.post(app, "lease", {}, "phone")[0], 200)

    def test_fast_owner_transfer_has_a_zero_frame_before_same_speed(self):
        class GatedPort(VirtualPort):
            def __init__(self):
                super().__init__()
                self.pause, self.inside, self.resume = (threading.Event() for _ in range(3))
                self.reads = 0
            def read(self, n):
                if self.pause.is_set():
                    self.inside.set()
                    self.resume.wait(3)
                self.reads += 1
                return super().read(n)
        port = GatedPort()
        base = self.virtual_base(lambda *a, **kw: port)
        app = self.console(Roomba=base)
        self.addCleanup(port.resume.set)
        until(lambda: base.snapshot()["online"])
        lease = app.claim("pc")
        self.assertEqual(self.command(app, lease, 1, "drive", direction="forward", speed=60)[0], 200)
        until(lambda: port.wheels == (60, 60))
        port.pause.set()
        self.assertTrue(port.inside.wait(.3))
        start = len(port.events)
        release = threading.Thread(target=lambda: self.post(app, "release", {"lease": lease}))
        release.start()
        try:
            until(lambda: base.direction is None, .25)
            status, next_owner = self.post(app, "lease", {}, "phone")
            if status == 200:  # Exercise the old immediate hand-off, if allowed.
                self.post(app, "command", dict(next_owner, seq=1, action="drive", direction="forward",
                                              speed=60, stamp=time.monotonic()), "phone")
        finally:
            port.pause.clear()
            port.resume.set()
            release.join(2)
        if status != 200:
            lease = app.claim("phone")
            app.act("phone", dict(lease=lease, seq=1, action="drive", direction="forward",
                                  speed=60, stamp=time.monotonic()))
        reads = port.reads
        until(lambda: port.reads >= reads+4 and port.wheels == (60, 60), .4)
        wheels = [cmd[:5] for cmd in port.events[start:] if cmd[0] == 145]
        self.assertEqual(wheels[:2], [roomba.wheel_bytes(0, 0), roomba.wheel_bytes(60, 60)])
        self.assertEqual(status, 409)

    def test_reordered_local_stop_cancels_target_and_rejects_old_motion(self):
        lift, _ = self.virtual_lift()
        app = self.console(Lift=lift)
        lease = app.claim("pc")
        lift.zero()
        self.assertEqual(self.command(app, lease, 1, "lift_target", mm=140)[0], 200)
        self.assertEqual(self.command(app, lease, 3, "head", head="lamp", axis="pan", degrees=0)[0], 200)
        self.assertEqual(self.command(app, lease, 2, "lift_stop")[0], 200)
        self.assertEqual((lift.target, lift.sign), (None, 0))
        self.assertEqual(self.command(app, lease, 2, "lift_stop")[0], 200)
        self.assertEqual(self.command(app, lease, 1, "lift_target", mm=140)[0], 409)
        self.assertEqual(lift.sign, 0)
        self.assertEqual(self.command(app, lease, 4, "lift_reference", mm=0)[0], 200)
        self.assertEqual(self.command(app, lease, 5, "lift_target", mm=70)[0], 200)
        self.command(app, lease, 2, "lift_stop")
        self.assertEqual((lift.target, lift.sign), (70, 1))


class StopRecoveryTests(IsolatedConsole):
    def test_single_usb_batch_does_not_reenable_any_drive_mode(self):
        class SingleBatch(VirtualPort):
            sent=False
            def read(self,n):
                data=super().read(n)
                if self.sent:return b""
                self.sent=True
                return data*4
        port=SingleBatch()
        base=self.virtual_base(lambda *a, **kw:port)
        until(lambda:base.snapshot()["confirming"])
        time.sleep(.16)
        self.assertFalse(base.snapshot()["online"])
        with self.assertRaises(ValueError):base.drive("forward",60)
        with self.assertRaises(ValueError):base.drive_arc(60,60,base.odom_epoch)
        with self.assertRaises(ValueError):base.drive_follow(60,60,base.odom_epoch,time.monotonic()+.3)
        self.assertEqual(port.wheels,(0,0))
        self.assertNotIn(bytes([131]),port.events)

    def test_bad_stream_write_cannot_silently_succeed(self):
        port=Mock()
        port.write.return_value=1
        with self.assertRaises(roomba.serial.SerialException):
            roomba.Roomba._write_stream(port,roomba.STREAM+roomba.RESUME_STREAM)

    def test_silent_open_handle_is_replaced_at_rest_without_restoring_motion(self):
        first,second=VirtualPort(),VirtualPort()
        opened=[]
        def reopen(*args,**kw):
            opened.append(True)
            return first if len(opened)==1 else second
        with patch("roomba.REOPEN_AFTER",.55):
            base=self.virtual_base(reopen)
            until(lambda:base.snapshot()["online"])
            epoch=base.odom_epoch
            base.view_until=time.monotonic()+4.
            first.streaming=False
            until(lambda:len(opened)==2 and base.snapshot()["online"])
            self.assertEqual(base.snapshot()["serial_reopens"],1)
            self.assertEqual(base.odom_epoch,epoch+1)
            self.assertEqual(second.wheels,(0,0))
            self.assertNotIn(bytes([131]),second.events)

    def test_stream_loss_drops_motion_and_one_epoch_survives_retries(self):
        class SilentPort(VirtualPort):
            silent=False
            def read(self,n):
                data=super().read(n)
                return b"" if self.silent else data
        port=SilentPort()
        base=self.virtual_base(lambda *a,**kw:port)
        until(lambda:base.snapshot()["online"])
        epoch=base.odom_epoch
        base.drive("forward",55)
        until(lambda:port.wheels==(55,55))
        port.silent=True
        until(lambda:port.wheels==(0,0) and not base.snapshot()["online"])
        self.assertTrue(base.snapshot()["zero_pending"])
        until(lambda:base.snapshot()["stream_retries"]>=2,3)
        self.assertEqual(base.odom_epoch,epoch+1)
        self.assertEqual(base.snapshot()["stream_losses"],1)
        self.assertGreater(base.snapshot()["last_valid_ms"],450)
        port.silent=False
        until(lambda:base.snapshot()["online"] and not base.zero_pending)
        self.assertIsNone(base.direction)
        self.assertEqual(port.wheels,(0,0))
        with self.assertRaises(ValueError): base.drive_arc(50,60,epoch)

    def test_base_requires_new_zero_telemetry_from_both_wheels(self):
        missing, wrong_wheel = threading.Event(), threading.Event()
        class LossyTelemetry(VirtualPort):
            def read(self, n):
                data = super().read(n)
                if missing.is_set():
                    return b""
                if wrong_wheel.is_set():
                    return frame(self.values | {42: 60})
                return data
        port = LossyTelemetry()
        base = self.virtual_base(lambda *a, **kw: port)
        app = self.console(Roomba=base)
        self.addCleanup(missing.clear)
        self.addCleanup(wrong_wheel.clear)
        until(lambda: base.snapshot()["online"])
        lease = app.claim("pc")
        self.command(app, lease, 1, "drive", direction="forward", speed=60)
        until(lambda: port.wheels == (60, 60))
        missing.set()
        self.assertEqual(self.post(app, "release", {"lease": lease})[0], 503)
        self.assertEqual(port.wheels, (0, 0))  # Host-side write succeeded.
        self.assertTrue(base.snapshot()["zero_pending"])
        wrong_wheel.set()
        missing.clear()
        until(lambda: base.snapshot().get("requested_wheels") == [60, 0])
        self.assertEqual(self.post(app, "lease", {}, "phone")[0], 409)
        wrong_wheel.clear()
        until(lambda: app.snapshot("phone")["control"] == "free")
        self.assertEqual(self.post(app, "lease", {}, "phone")[0], 200)

    def test_short_zero_and_disconnected_uart_stay_unconfirmed_across_reopen(self):
        broken, short = threading.Event(), threading.Event()
        class ShortWrite(VirtualPort):
            def read(self, n):
                data = super().read(n)
                if broken.is_set():
                    raise roomba.serial.SerialException("virtual receive link lost")
                return data
            def write(self, data):
                if broken.is_set() and data.startswith(roomba.wheel_bytes(0, 0)):
                    short.set()
                    return 2
                return super().write(data)
        port = ShortWrite()
        def open_port(*args, **kwargs):
            if broken.is_set():
                raise roomba.serial.SerialException("virtual cable unplugged")
            return port
        base = self.virtual_base(open_port)
        app = self.console(Roomba=base)
        self.addCleanup(broken.clear)
        until(lambda: base.snapshot()["online"])
        lease = app.claim("pc")
        self.command(app, lease, 1, "drive", direction="forward", speed=60)
        until(lambda: port.wheels == (60, 60))
        broken.set()
        until(lambda: app.owner is None)  # The link fault itself must revoke control.
        self.assertEqual(self.post(app, "stop", {})[0], 503)
        self.assertTrue(short.is_set())
        self.assertTrue(base.snapshot()["stop_unconfirmed"])
        self.assertEqual(app.snapshot("pc")["stop_pending"], ["base"])
        self.assertNotEqual(self.post(app, "lease", {}, "phone")[0], 200)
        self.assertEqual(port.wheels, (60, 60))
        broken.clear()
        until(lambda: base.snapshot()["online"] and app.snapshot("phone")["control"] == "free", 4)
        self.assertEqual(port.wheels, (0, 0))
        self.assertEqual(self.post(app, "lease", {}, "phone")[0], 200)

    def test_lift_readback_fault_invalidates_estimate_and_retries(self):
        lift, gpio = self.virtual_lift()
        app = self.console(Lift=lift)
        lease = app.claim("pc")
        self.command(app, lease, 1, "lift_zero")
        self.command(app, lease, 2, "lift_target", mm=140)
        try:
            gpio.gpio_read.return_value = 1
            self.assertEqual(self.command(app, lease, 3, "lift_stop")[0], 503)
            self.assertIsNone(lift.position)
            self.assertIn("lift", app.snapshot("pc")["stop_pending"])
            self.assertEqual(self.post(app, "lease", {}, "phone")[0], 409)
        finally:
            gpio.gpio_read.return_value = 0
        until(lambda: app.snapshot("phone")["control"] == "free")
        self.assertEqual(lift.sign, 0)
        self.assertIsNone(lift.position)

    def test_camera_release_keeps_board_lock_and_retries_both_full_off_bits(self):
        head = devices.CameraHead()
        head.board = Mock()
        head.board.release.side_effect = OSError("legacy release closed its fd")
        with tempfile.TemporaryFile() as lock_file, patch.object(devices, "lgpio") as gpio:
            head.lock_file = lock_file
            gpio.i2c_read_byte_data.side_effect = lambda fd, reg: 0 if reg == 13 else 0x10
            with self.assertRaises(OSError):
                head.stop()
            registers = [call.args[1] for call in gpio.i2c_write_byte_data.call_args_list]
            self.assertEqual(registers, [13, 9])
            self.assertFalse(lock_file.closed)
            with self.assertRaises(OSError):
                head._open()
            gpio.i2c_read_byte_data.side_effect = None
            gpio.i2c_read_byte_data.return_value = 0x10
            head.stop()
            self.assertTrue(lock_file.closed)
            self.assertIsNone(head.lock_file)

    def test_slow_snapshot_and_ambient_read_do_not_extend_target_lease(self):
        lift, _ = self.virtual_lift()
        ambient, vision = Mock(), Mock()
        sensor_read, snapshot_read, resume = (threading.Event() for _ in range(3))
        def slow_read(entered):
            entered.set()
            resume.wait(3)
            return {}
        ambient.read.side_effect = lambda: slow_read(sensor_read)
        vision.state.side_effect = lambda: slow_read(snapshot_read)
        app = self.console(Lift=lift, Ambient=ambient, Vision=vision)
        try:
            self.assertTrue(sensor_read.wait(.3))
            with patch.object(control, "LEASE_SECONDS", .20):
                lease = app.claim("pc")
                self.command(app, lease, 1, "lift_zero")
                self.command(app, lease, 2, "lift_target", mm=140)
                reader = threading.Thread(target=app.snapshot, args=("pc",))
                reader.start()
                self.assertTrue(snapshot_read.wait(.3))
                until(lambda: lift.sign == 0 and app.owner is None, .45)
                self.assertIsNone(lift.target)
        finally:
            resume.set()
        reader.join(1)

    def test_failed_same_device_command_cannot_hide_stale_stamp_stop(self):
        lift, _ = self.virtual_lift()
        app = self.console(Lift=lift)
        lease = app.claim("pc")
        self.command(app, lease, 1, "lift_zero")
        self.command(app, lease, 2, "lift_target", mm=140)
        self.assertEqual(self.command(app, lease, 4, "lift_target", mm=201)[0], 400)
        self.assertEqual(self.post(app, "command", dict(lease=lease, seq=3, stamp=0,
                                                       action="lift_stop"))[0], 200)
        self.assertEqual((lift.target, lift.sign), (None, 0))

    def test_old_head_stop_preserves_newer_queued_and_inflight_motions(self):
        for in_flight in (False, True):
            with self.subTest(in_flight=in_flight):
                lamp = Mock()
                pause, entered, resume = (threading.Event() for _ in range(3))
                events, results = [], {}
                def gate():
                    if pause.is_set():
                        entered.set()
                        resume.wait(2)
                def tick(_dt):
                    if not in_flight:
                        gate()
                def move(*_args):
                    if in_flight:
                        gate()
                    events.append("move")
                lamp.tick.side_effect = tick
                lamp.set.side_effect = move
                lamp.stop.side_effect = lambda: events.append("stop")
                app = self.console(LightHead=lamp)
                lease = app.claim("pc")
                def send(seq, action, **fields):
                    results[seq] = self.command(app, lease, seq, action, head="lamp", **fields)[0]
                pause.set()
                newer = threading.Thread(target=send, args=(3, "head"), kwargs=dict(axis="pan", degrees=10))
                older = threading.Thread(target=send, args=(2, "head_stop"))
                try:
                    if not in_flight:
                        self.assertTrue(entered.wait(.3))
                    newer.start()
                    self.assertTrue(entered.wait(.3))
                    until(lambda: app.seq == 3, .3)
                    older.start()
                    until(lambda: app.outputs["lamp"].stopping is not None, .3)
                finally:
                    resume.set()
                    if newer.ident: newer.join(1)
                    if older.ident: older.join(1)
                self.assertEqual(results[3], 200)
                self.assertEqual(results[2], 409 if in_flight else 200)
                expected = ["move"] if in_flight else ["stop", "move"]
                self.assertEqual(events, expected)
                self.assertEqual(self.command(app, lease, 2, "head_stop", head="lamp")[0], 409)
                self.assertEqual(events, expected)
                app.close()

    def test_shutdown_drains_inflight_output_and_cancels_queued_motion(self):
        lamp = Mock()
        entered, resume = threading.Event(), threading.Event()
        events, results = [], {}
        def slow_move(_axis, degrees):
            entered.set()
            resume.wait(3)
            events.append(degrees)
        lamp.set.side_effect = slow_move
        lamp.stop.side_effect = lambda: events.append("off")
        app = self.console(LightHead=lamp)
        lease = app.claim("pc")
        def move(seq):
            results[seq] = self.command(app, lease, seq, "head", head="lamp", axis="pan", degrees=seq)[0]
        first = threading.Thread(target=move, args=(1,))
        second = threading.Thread(target=move, args=(2,))
        closing = threading.Thread(target=app.close)
        try:
            first.start()
            self.assertTrue(entered.wait(.3))
            second.start()
            until(lambda: app.seq == 2, .3)
            closing.start()
            until(lambda: app.outputs["lamp"].closed, .75)
        finally:
            resume.set()
            for thread in (first, second, closing):
                if thread.ident: thread.join(2)
        self.assertEqual(results[2], 409)
        self.assertEqual(events, [1, "off"])
        self.assertFalse(app.outputs["lamp"].thread.is_alive())

    def test_service_exit_stops_other_outputs_while_uart_drain_is_blocked(self):
        import park
        entered, resume = threading.Event(), threading.Event()
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            chip = root/"fe20c000.pwm"/"pwmchip0"
            for axis in (0,1):
                (chip/f"pwm{axis}").mkdir(parents=True)
            (chip/"pwm0/enable").mkdir()  # First channel fails its file write.
            (chip/"pwm1/enable").write_text("1")
            (root/"run"/str(os.getuid())).mkdir(parents=True)
            def local_path(name):
                return root/"run" if name == "/run/user" else chip.parent
            def flush():
                entered.set()
                resume.wait(2)
            def camera_write(_fd, reg, _value):
                if reg == 9:
                    raise OSError("injected S0 failure")
            with patch.object(park, "Path", side_effect=local_path), patch.object(park, "lgpio") as gpio, \
                 patch.object(park.serial, "Serial") as serial_port:
                uart = serial_port.return_value.__enter__.return_value
                uart.write.side_effect = len
                uart.flush.side_effect = flush
                gpio.gpio_read.return_value = 0
                gpio.i2c_write_byte_data.side_effect = camera_write
                gpio.i2c_read_byte_data.return_value = 0x10
                parking = threading.Thread(target=park.main)
                parking.start()
                try:
                    self.assertTrue(entered.wait(.5))
                    until(lambda: ((chip/"pwm1/enable").read_text() == "0"
                                   and gpio.gpio_read.called and gpio.i2c_read_byte_data.called), .5)
                    self.assertIn(13, [call.args[1] for call in gpio.i2c_write_byte_data.call_args_list])
                finally:
                    resume.set()
                    parking.join(2)


if __name__=="__main__": unittest.main(verbosity=2)
