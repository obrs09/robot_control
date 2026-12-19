"""Experiment recording tests on a workstation. No hardware, camera or LAN required."""
import csv
import io
import json
import tempfile
import threading
import time
import unittest
from http.server import ThreadingHTTPServer
from pathlib import Path
from unittest.mock import Mock, patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import test_controls as fixtures
import recording
import server
import vision


def rows(contents):
    return list(csv.DictReader(io.StringIO(contents.decode("utf-8-sig"))))


class RecordingTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.directory = Path(folder.name)
        self.sample = {
            "base_mode":"arc", "base":{"online":True, "requested_wheels":[52,63], "encoders":[101,102],
                                       "odom_mm":[340,-50], "heading_deg":-7.25, "near":3, "cliff":[0,1,0,0]},
            "arc":{"radius_m":2, "estimated_m":1.96, "sweep_deg":-11.1, "aligning":False},
            "camera_head":{"offset":[5,-7], "position":[1.4,None], "target":[3,None]},
            "vision":{"sequence":5, "box":[10,20,110,200], "score":.86, "capture":45.9},
            "lamp_head":{"position":[2,3], "target":[4,5], "beam_elevation_deg":33},
            "lamp_sync":{"mode":"arc","angles":[4,5]}, "ambient":[34,56],
            "lift":{"mm":92.4,"target":100,"direction":1}, "pi_c":55.2,
            "notice":"=unsafe\ntext", "unrelated_private_field":"should-not-appear"}
        self.rec = recording.ExperimentRecorder(lambda:self.sample, self.directory)
        self.addCleanup(self.rec.close)

    def finish(self, run_id):
        self.rec.action(run_id)
        fixtures.until(lambda:not self.rec.status()["active"])
        self.assertFalse(self.rec.status()["error"])
        path, size, info = self.rec.download(run_id)
        self.assertEqual(size,path.stat().st_size)
        self.assertFalse(info["partial"])
        return rows(path.read_bytes())

    def test_csv_schema_order_markers_and_history_across_restart(self):
        run_id = self.rec.start("圆弧_01",75)["id"]
        fixtures.until(lambda:self.rec.status()["samples"]>=2)
        self.assertEqual(self.rec.history(),[])
        with self.assertRaises(recording.RecordingConflict):
            self.rec.download(run_id)
        self.rec.action(run_id, mark=True)
        self.rec.event("arc_stop","人离开画面")
        data = self.finish(run_id)
        self.assertEqual(len(recording.COLUMNS),len(set(recording.COLUMNS)))
        self.assertNotIn("should-not-appear",str(data))
        self.assertEqual([r["event"] for r in data if r["row_type"]=="event"],["marker","arc_stop","recording_end"])
        times = [float(r["elapsed_s"]) for r in data]
        self.assertEqual(times,sorted(times))
        for key,value in dict(experiment_id="圆弧_01",initial_speed_setting_mm_s="75",sample_no="1",
                              wheel_cmd_left_mm_s="52",wheel_cmd_right_mm_s="63",odom_y_mm="-50",
                              arc_estimated_m="1.96",arc_sweep_deg="-11.1",arc_aligning="0",
                              box_left_px="10",frame_seq="5",detection_score="0.86",tracking_error_y_px="-7",
                              camera_tilt_cmd_deg="",lamp_tilt_target_deg="5",beam_est_elevation_deg="33",
                              lift_est_mm="92.4",ambient_ir="56",cliff_front_left="1",notice="'=unsafe text").items():
            self.assertEqual(data[0][key],value,key)
        restarted = recording.ExperimentRecorder(dict,self.directory)
        self.assertEqual(restarted.history()[0]["id"],run_id)
        self.assertEqual(restarted.download(run_id)[2]["name"],"圆弧_01")

    def test_no_overwrite_or_stale_stop_and_bounded_time(self):
        first = self.rec.start("repeat")["id"]
        with self.assertRaises(recording.RecordingConflict):
            self.rec.start("repeat")
        self.finish(first)
        with patch.object(recording,"MAX_SECONDS",.15):
            second = self.rec.start("repeat")["id"]
            self.assertNotEqual(first,second)
            for mark in (True,False):
                with self.assertRaises(recording.RecordingConflict):
                    self.rec.action(first,mark)
            fixtures.until(lambda:not self.rec.status()["active"])
        self.assertIn("时限",self.rec.status()["reason"])
        self.assertEqual(len(self.rec.history()),2)

    def test_bad_label_invalid_speed_and_foreign_files(self):
        for name in ("../etc", "=formula", "a\nb", [], None, "x"*49):
            with self.assertRaises(ValueError):
                self.rec.start(name)
        for speed in (True,5,151,62.5):
            with self.assertRaises(ValueError):
                self.rec.start("",speed)
        (self.directory/"other.csv").write_text("unrelated")
        self.assertEqual(self.rec.history(),[])
        with self.assertRaises(FileNotFoundError):
            self.rec.download("../other.csv")

    def test_recovery_excludes_torn_last_line(self):
        key="20261204T120000Z-a123bcde"
        path=self.directory/(key+"_arc.csv.part")
        path.write_bytes(b"event,elapsed_s\r\nmarker,1.0\r\npartial")
        file,size,info=self.rec.download(key)
        self.assertTrue(info["partial"])
        self.assertEqual(file.read_bytes()[:size],b"event,elapsed_s\r\nmarker,1.0\r\n")

    def test_failed_storage_and_recovery(self):
        with patch.object(recording,"MAX_BYTES",1):
            self.rec.start("full")
            fixtures.until(lambda:not self.rec.status()["active"])
            self.assertIn("空间不足",self.rec.status()["error"])
        with patch.object(recording.os,"fsync",side_effect=OSError("fixture I/O error")),self.assertLogs("lighting","ERROR"):
            run_id=self.rec.start("interrupted")["id"]
            self.rec.action(run_id)
            fixtures.until(lambda:not self.rec.status()["active"])
        self.assertTrue(self.rec.status()["error"])
        self.assertTrue(self.rec.download(run_id)[2]["partial"])
        self.finish(self.rec.start("retry")["id"])

    def test_shutdown_publishes_csv_and_handles_missing_devices(self):
        self.sample={"base":{"online":False},"follow":{"goal_m":3.0,"estimated_m":3.24,"bearing_deg":6.5}}
        run_id=self.rec.start("")["id"]
        self.rec.close()
        data=rows(self.rec.download(run_id)[0].read_bytes())
        self.assertEqual((data[0]["base_online"],data[0]["encoder_left"],data[0]["follow_estimated_m"]),("0","","3.24"))
        self.assertEqual(data[-1]["reason"],"驾驶台关闭")

    def test_record_raw_score_and_serial_state_even_without_a_box(self):
        row=recording.telemetry(dict(vision=dict(people=0,best_person_score=.08,detector_percent=15,person_percent=25),
                                     base=dict(stream_losses=3,last_rx_ms=240,last_valid_ms=900,serial_reopens=1)))
        self.assertEqual([row[k] for k in ("best_person_score","detector_percent","person_percent","detection_score")],
                         [.08,15,25,None])
        self.assertEqual((row["stream_losses"],row["last_rx_ms"],row["last_valid_ms"],row["serial_reopens"]),(3,240,900,1))

    def test_vision_uses_same_fresh_detection_and_omits_ambiguous_boxes(self):
        v=vision.Vision.__new__(vision.Vision)
        v.lock, v.mode, v.target = threading.Lock(), "detect", "person"
        v.raw, v.fps, v.error, v.unavailable={},3,"",{"person":{}}
        v.model=dict(sequence=10, capture=time.monotonic(), fresh=True, people=[dict(box=[1,2,3,4],score=.97)])
        self.assertNotIn("box",v.state())
        self.assertEqual(v.state(recording=True)["score"],.97)
        v.model["people"]*=2
        self.assertNotIn("score",v.state(recording=True))
        v.model["capture"]-=10
        self.assertNotIn("sequence",v.state(recording=True))
        v.target="face"
        v.unavailable["face"]={}
        v.model=dict(sequence=12,capture=time.monotonic(),fresh=True,faces=[dict(box=[5,6,7,8],score=.89)])
        self.assertEqual(v.state(recording=True)["box"],[5,6,7,8])


class EndToEndTests(fixtures.IsolatedConsole):
    def setUp(self):
        folder=tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.port=fixtures.VirtualPort()
        base=self.virtual_base(lambda *a,**kw:self.port)
        stub={name:Mock() for name in ("Lift","CameraHead","LightHead","Vision","Ambient")}
        for device in stub.values():
            device.state.return_value={}
        stub["Ambient"].value=None
        self.robot=self.console(Roomba=base,**stub)
        self.rec=self.robot.recorder
        self.rec.directory=Path(folder.name)
        fixtures.until(lambda: self.robot.outputs["base"].state.get("online"))

    def test_telemetry_survives_lease_loss_without_renewing_or_resuming_motion(self):
        app=self.robot
        lease=app.claim("pc")
        run_id=self.rec.start("disconnect")["id"]
        self.assertEqual(self.command(app,lease,1,"drive",direction="forward",speed=60)[0],200)
        fixtures.until(lambda:self.port.wheels==(60,60))
        fixtures.until(lambda:self.rec.status()["samples"]>=3)
        with app.lock:
            app.last_seen=time.monotonic()-4
        fixtures.until(lambda:app.owner is None and self.port.wheels==(0,0))
        fixtures.until(lambda:app.outputs["base"].state.get("last_zero_ack_s"))
        n=self.rec.status()["samples"]
        fixtures.until(lambda:self.rec.status()["samples"]>n)
        self.rec.action(run_id)
        fixtures.until(lambda:not self.rec.status()["active"])
        data=rows(self.rec.download(run_id)[0].read_bytes())
        self.assertTrue(any(r["wheel_cmd_left_mm_s"]=="60" for r in data))
        self.assertIn("控制连接超时",[r["reason"] for r in data if r["event"]=="halt"])
        stopped=next(r for r in data if r["last_zero_ack_s"])
        self.assertLessEqual(float(stopped["last_zero_request_s"]),float(stopped["last_zero_write_s"]))
        self.assertLessEqual(float(stopped["last_zero_write_s"]),float(stopped["last_zero_ack_s"]))
        self.assertEqual(stopped["wheel_cmd_right_mm_s"],"0")
        self.assertIsNone(app.owner)

    def test_recorder_blocked_on_io_does_not_block_all_stop(self):
        blocked,release=threading.Event(),threading.Event()
        original=recording.shutil.disk_usage
        def slow(path):
            blocked.set()
            release.wait(5)
            return original(path)
        with patch.object(recording.shutil,"disk_usage",side_effect=slow):
            try:
                self.rec.start("blocked")
                self.assertTrue(blocked.wait(1))
                self.robot.claim("pc")
                done=threading.Event()
                def stop():
                    self.robot.halt()
                    done.set()
                threading.Thread(target=stop,daemon=True).start()
                self.assertTrue(done.wait(1))
                self.assertIsNone(self.robot.owner)
            finally:
                release.set()
        self.rec.close()

    def test_authenticated_viewer_round_trip_including_csv_download(self):
        http=ThreadingHTTPServer(("127.0.0.1",0),server.Handler)
        http.robot=self.robot
        http.pairing=Mock()
        http.pairing.identity.side_effect=lambda header:"viewer" if header=="fixture" else None
        threading.Thread(target=http.serve_forever,daemon=True).start()
        self.addCleanup(http.server_close)
        self.addCleanup(http.shutdown)
        def call(path="",data=None,paired=True):
            url=f"http://127.0.0.1:{http.server_port}/api/recordings"+path
            headers={"Content-Type":"application/json"}
            if paired:
                headers["Cookie"]="fixture"
            body=None if data is None else json.dumps(data).encode()
            try:
                with urlopen(Request(url,data=body,headers=headers),timeout=3) as reply:
                    if reply.headers.get_content_type()=="text/csv":
                        self.assertIn("attachment",reply.headers["Content-Disposition"])
                        return reply.status,rows(reply.read())
                    return reply.status,json.load(reply)
            except HTTPError as exc:
                return exc.code,json.load(exc)
        self.assertEqual(call(paired=False)[0],401)
        self.assertEqual(call("/start",{},False)[0],401)
        self.assertEqual(call("/start",{"name":"../test"})[0],400)
        key=call("/start",{"name":"中文 1","speed":70})[1]["id"]
        self.assertEqual(call("/start",{})[0],409)
        self.assertEqual(call("/stop",{"id":"stale"})[0],409)
        self.assertEqual(call("/mark",{"id":key})[1]["marks"],1)
        self.assertEqual(call("/stop",{"id":key})[0],200)
        fixtures.until(lambda:not self.rec.status()["active"])
        self.assertEqual(call()[1]["files"][0]["id"],key)
        self.assertEqual(call("/"+key,paired=False)[0],401)
        self.assertEqual(call("/unknown")[0],404)
        code,records=call("/"+key)
        self.assertEqual(code,200)
        self.assertIn("marker",[r["event"] for r in records])
        self.assertEqual(records[0]["experiment_id"],"中文 1")
        self.assertIsNone(self.robot.owner)
        self.assertFalse(any(cmd[0]==145 and cmd[1:5]!=bytes(4) for cmd in self.port.events))
        self.robot.lift.jog.assert_not_called()
        self.robot.lamp.aim.assert_not_called()
        self.robot.camera.track.assert_not_called()
