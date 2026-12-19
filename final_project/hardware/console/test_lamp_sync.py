"""Nominal optics, real dispatch and both gimbal drivers, with isolated outputs."""
import json
import math
import os
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

import numpy as np
import test_controls as fixtures  # Installs the workstation GPIO stub before driver imports.
import control
import devices
from lamp_sync import Alignment
from camera_to_head import lamp_angles, transforms


class GeometryTests(unittest.TestCase):
    def test_level_beam_and_metre_target_from_the_measured_home(self):
        mount = Alignment()
        np.testing.assert_allclose(mount.angles(0, 0, 0, None), [0, -30], atol=1e-8)
        for height, command in ((0, -46.68420527), (200, -56.02224290)):
            pan, tilt = mount.angles(0, 0, height, 1000)
            self.assertAlmostEqual(pan, -.27000639, 7)
            self.assertAlmostEqual(tilt, command, 7)

    def test_an_unpowered_camera_axis_cannot_supply_a_remembered_direction(self):
        camera = dict(ready=True, enabled=[True, False], position=[30, 0])
        with self.assertRaisesRegex(ValueError, "相机云台回中"):
            Alignment().target((1, camera), (1, {}), [(-135, 135), (-90, 90)], None, 1.1)

    def test_reference_axis_intersection_at_both_lift_endpoints(self):
        for height,pitch in [(0,-16.68420527),(200,-26.02224290)]:
            yaw,tilt=lamp_angles(0,0,height,1000)
            self.assertAlmostEqual(yaw,-.27000639,7)
            self.assertAlmostEqual(tilt,pitch,7)

    def test_commanded_lamp_axis_contains_camera_point_across_travel(self):
        for pan in (-85,0,70):
            for up in (-24,0,62):
                for height in (0,95,200):
                    for distance in (400,1500,5200):
                        for tray in (-6,6):
                            yaw,tilt=lamp_angles(pan,up,height,distance,tray)
                            h=transforms(height,pan,up,yaw,tilt,tray)["H_from_C"]
                            x,y,z,_ = np.array(h) @ [0,0,distance,1]
                            self.assertGreater(x,0)
                            np.testing.assert_allclose([y,z],0,atol=1e-8)

    def test_parallel_pitch_sign_and_lamp_boresight_adjustments(self):
        for height in (0,200):
            np.testing.assert_allclose(lamp_angles(35,21,height,None),[35,21])
        np.testing.assert_allclose(Alignment().angles(35,-21,0,None), [35, -9])
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/"mount.json"
            path.write_text(json.dumps(dict(tray_forward_mm=5,pan_sign=-1,tilt_sign=1,pan_zero_deg=2,tilt_zero_deg=-3)))
            cfg,error=Alignment.load(path)
            self.assertEqual(error,"")
            a,b=lamp_angles(35,21,100,800,5)
            np.testing.assert_allclose(cfg.angles(35,-21,100,800),[2-a,b-3])
            for bad in ({"pan_sign":0},{"tilt_zero_deg":float("nan")},{"tray_forward_mm":7},{"typo":1}):
                path.write_text(json.dumps(bad))
                self.assertIsNone(Alignment.load(path)[0])
        with self.assertRaises(ValueError): lamp_angles(0,90)

    def test_legacy_level_commands_and_reversed_mount_without_optics_module(self):
        with tempfile.TemporaryDirectory() as td:
            path = Path(td)/"mount.json"
            for sign, old_level, expected_home in ((1, 0, 30), (-1, 0, 30), (1, -32, 32), (-1, 32, 32)):
                with self.subTest(sign=sign, old_level=old_level):
                    path.write_text(json.dumps(dict(tilt_sign=sign, tilt_zero_deg=old_level)))
                    mount, error = Alignment.load(path)
                    self.assertEqual(error, "")
                    self.assertEqual(mount.beam_elevation(0), expected_home)
                    _, command = mount.angles(0, 0, 0, None)
                    self.assertAlmostEqual(command, -sign * expected_home)
                    self.assertAlmostEqual(mount.beam_elevation(command), 0)
            path.write_text('{"tilt_sign":-1,"center_elevation_deg":33}')
            with patch("lamp_sync.lamp_angles", None):
                mount, error = Alignment.load(path)
            self.assertIn("安装模型", error)
            self.assertEqual(mount.tilt_limits([-70, 50]), [-57, 50])
            for invalid in ({"center_elevation_deg": 91}, {"center_elevation_deg": False},
                            {"center_elevation_deg": 30, "tilt_zero_deg": -10}):
                path.write_text(json.dumps(invalid))
                self.assertIsNone(Alignment.load(path)[0])


class MemoryHat:
    def __init__(self, limits):
        self.limits=np.array(limits,dtype=float)
        self.position=np.zeros(2)
        self.known=np.zeros(2,dtype=bool)
        self.enabled=np.zeros(2,dtype=bool)
        self.pan_scale,self.pan_zero,self.has_output=8.3,90.,False

    def enable(self):
        self.has_output=True
        self.known |= self.enabled

    def move(self, target):
        self.position[self.enabled]=np.asarray(target)[self.enabled]
        self.known |= self.enabled

    def release(self):
        self.enabled[:]=False
        self.has_output=False


class SyncConsoleTests(fixtures.IsolatedConsole):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        root=Path(tmp.name)
        self.paths=[root/"pwm0",root/"pwm1"]
        for p in self.paths:
            p.mkdir()
            (p/"enable").write_text("0")
            (p/"duty_cycle").write_text("0")
        for context in (patch.object(devices,"DIRECTORY",root),patch.object(devices,"Waveshare",MemoryHat),
                        patch.object(devices,"pwm_channels",return_value=self.paths),
                        patch.object(devices,"LAMP_RANGE",root/"absent.json"),
                        patch.dict(os.environ,XDG_STATE_HOME=tmp.name),
                        patch.object(control.Alignment,"load",return_value=(Alignment(),""))):
            context.start()
            self.addCleanup(context.stop)
        lift,gpio=self.virtual_lift()
        gpio.i2c_read_byte_data.return_value=0
        self.app=self.console(CameraHead=devices.CameraHead(),LightHead=devices.LightHead(),Lift=lift)
        self.lease=self.app.claim("pc")
        self.seq=0

    def send(self, action, **fields):
        self.seq+=1
        return self.command(self.app,self.lease,self.seq,action,**fields)[0]

    def arm_camera(self):
        self.assertEqual(self.send("center",head="camera"),200)
        fixtures.until(lambda:self.app.outputs["camera"].state["enabled"]==[True,True])

    def enabled(self):
        return [(p/"enable").read_text().strip() for p in self.paths]

    def sync(self):
        return self.app.snapshot("pc")["lamp_sync"]

    def enable_point(self):
        self.arm_camera()
        self.assertEqual(self.send("lift_zero"),200)
        fixtures.until(lambda:self.app.outputs["lift"].state["height_referenced"])
        self.assertEqual(self.send("lamp_sync",mode="point",distance_mm=1000),200)
        fixtures.until(lambda:self.sync()["angles"] is not None)

    def test_home_and_upper_stop_at_the_driver_and_http_entry_points(self):
        self.assertEqual(self.send("head", head="lamp", axis="tilt", degrees=60.1), 400)
        self.assertEqual(self.send("head_reference", head="lamp", axis="tilt", degrees=90), 400)
        self.assertEqual(self.enabled(), ["0", "0"])
        self.assertEqual(self.send("center", head="lamp"), 200)
        lamp = self.app.lamp
        self.assertEqual(lamp.state()["position"], [0, 0])
        self.assertEqual(lamp.state()["beam_elevation_deg"], 30)
        self.assertEqual([path.joinpath("duty_cycle").read_text() for path in self.paths], ["1500000", "1500000"])
        self.assertEqual(self.send("head", head="lamp", axis="tilt", degrees=60), 200)
        # The displayed angle rounds to 90 before the last PWM write on some ticks.
        fixtures.until(lambda: abs(lamp.pos[1]-60) <= .001)
        self.assertEqual(lamp.state()["beam_elevation_deg"],90)
        self.assertEqual(self.paths[1].joinpath("duty_cycle").read_text(), "2167000")

    def test_reversed_asymmetric_pwm_and_tighter_local_limits(self):
        limits = self.paths[0].parent/"asymmetric.json"
        axis = dict(degrees=[-80, 45], pulse_us=[2300, 1400, 800])
        limits.write_text(json.dumps(dict(pan=axis, tilt=axis)))
        with patch.object(devices, "LAMP_RANGE", limits):
            lamp = devices.LightHead(Alignment(tilt_sign=-1))
            self.assertEqual(lamp.limits[1], [-60, 45])
            with self.assertRaises(ValueError): lamp.aim((10, -60.1))
            self.assertEqual(self.enabled(), ["0", "0"])
            lamp.set(1, -60)
            self.assertEqual(lamp.state()["beam_elevation_deg"], 90)
            self.assertEqual((self.paths[1]/"duty_cycle").read_text(), "2075000")
            lamp.stop()
            lamp = devices.LightHead()
            self.assertEqual(lamp.limits[1], [-80, 45])
            self.assertEqual(lamp.state()["max_elevation_deg"], 75)

    def test_old_parked_tilt_beyond_ceiling_is_ignored_on_restart(self):
        lamp = self.app.lamp
        parked = lamp.parked.path
        parked.parent.mkdir(parents=True, exist_ok=True)
        parked.write_text(json.dumps(dict(geometry=[lamp.pulse_degrees, lamp.pulses], angles=[20, 85])))
        restored = devices.LightHead()
        self.assertEqual(restored.state()["parked"], [20, None])
        self.assertIsNone(restored.state()["beam_elevation_deg"])
        self.assertEqual(self.enabled(), ["0", "0"])

    def test_invalid_direction_cannot_bypass_the_upper_stop_on_either_side(self):
        lamp = devices.LightHead(None)
        for command in (-60.1, 60.1):
            with self.assertRaises(ValueError): lamp.aim((0, command))
        self.assertEqual(self.enabled(), ["0", "0"])
        lamp.center()
        self.assertIsNone(lamp.state()["beam_elevation_deg"])
        lamp.stop()

    def test_no_output_on_claim_or_invalid_missing_and_unauthorized_input(self):
        self.assertEqual(self.sync()["mode"],"off")
        self.assertEqual(self.enabled(),["0","0"])
        self.assertEqual(self.send("lamp_sync",mode="parallel"),400)
        self.arm_camera()
        self.assertEqual(self.send("lamp_sync",mode="point",distance_mm=1000),400)
        for distance in (None,False,0,-1,"1000",float("nan"),float("inf"),10**450):
            self.assertEqual(self.send("lamp_sync",mode="point",distance_mm=distance),400)
        self.assertEqual(self.send("lamp_sync",mode="typo"),400)
        packet=dict(action="lamp_sync",mode="parallel",lease=self.lease,seq=100,stamp=time.monotonic())
        self.assertEqual(self.post(self.app,"command",packet,identity="phone")[0],409)
        self.assertEqual(self.post(self.app,"command",dict(packet,stamp=0))[0],409)
        self.assertEqual(self.enabled(),["0","0"])
        self.assertEqual(self.sync()["mode"],"off")

    def test_point_follows_estimated_height_and_stops_if_reference_is_lost(self):
        self.enable_point()
        np.testing.assert_allclose(self.sync()["angles"],[-.27000639,-46.68420527],atol=1e-6)
        self.assertAlmostEqual(self.sync()["beam_elevation_deg"], -16.68420527, 6)
        self.assertEqual(self.send("lift",direction="extend"),200)
        fixtures.until(lambda:self.sync()["angles"][1]<-46.75)
        self.assertFalse(self.app.lift.checked)
        self.assertEqual(self.send("lift_stop"),200)
        self.assertEqual(self.send("lift_reference",mm=200),200)
        fixtures.until(lambda:abs(self.sync()["angles"][1]+56.02224)<.001)
        self.assertAlmostEqual(self.sync()["beam_elevation_deg"], -26.02224290, 6)
        self.assertEqual(self.send("lift_reference",mm=None),200)
        fixtures.until(lambda:self.sync()["mode"]=="off" and self.enabled()==["0","0"])
        self.assertIn("高度",self.sync()["note"])
        self.assertEqual(self.send("lift_zero"),200)
        self.assertEqual(self.sync()["mode"],"off")

    def test_manual_camera_and_face_follow_drive_only_the_lamp_slave(self):
        self.arm_camera()
        self.assertEqual(self.send("lamp_sync",mode="parallel"),200)
        self.assertEqual(self.send("head",head="camera",axis="pan",degrees=12),200)
        fixtures.until(lambda:self.sync()["angles"] is not None and abs(self.sync()["angles"][0]-12)<.01)
        self.assertEqual(self.send("head",head="lamp",axis="tilt",degrees=10),409)
        self.assertEqual(self.send("vision",mode="follow"),200)
        face=dict(target="face",faces=[{"score":.95,"box":[820,220,980,428]}],width=1152,height=648,fresh=True)
        for i in (1,2):
            self.app.vision.observation.return_value=dict(face,capture=time.monotonic(),sequence=i)
            fixtures.until(lambda:self.app.camera.seq is not None and self.app.camera.seq[0]==i)
        fixtures.until(lambda:self.sync()["angles"][0]<11)
        self.assertEqual(self.app.lift.sign,0)
        self.app.roomba.drive.assert_not_called()
        self.assertEqual(self.send("vision",mode="detect"),200)
        self.assertEqual(self.enabled(),["0","0"])
        self.assertEqual(self.sync()["mode"],"off")

    def test_unreachable_second_axis_never_starts_the_first(self):
        self.arm_camera()
        self.assertEqual(self.send("lift_zero"),200)
        fixtures.until(lambda:self.app.outputs["lift"].state["height_referenced"])
        self.app.lamp.limits=[[-135.,135.],[-38.,12.]]
        self.assertEqual(self.send("lamp_sync",mode="point",distance_mm=1000),400)
        self.assertEqual(self.enabled(),["0","0"])
        self.assertEqual([(p/"duty_cycle").read_text() for p in self.paths],["0","0"])
        self.assertEqual(self.send("lamp_sync",mode="parallel"),200)
        fixtures.until(lambda:self.enabled()==["1","1"])
        self.assertEqual(self.send("head",head="camera",axis="tilt",degrees=20),200)
        fixtures.until(lambda:self.sync()["mode"]=="off" and self.enabled()==["0","0"])
        self.assertIn("俯仰",self.sync()["note"])

    def test_camera_worker_stall_cuts_lamp_without_waiting_for_camera_io(self):
        self.enable_point()
        entered,proceed=threading.Event(),threading.Event()
        def blocked(*args):
            entered.set()
            proceed.wait(3)
        with patch.object(self.app.camera,"tick",side_effect=blocked):
            try:
                self.assertTrue(entered.wait(1))
                fixtures.until(lambda:self.enabled()==["0","0"],1.2)
                self.assertEqual(self.sync()["mode"],"off")
                self.assertIn("过期",self.sync()["note"])
            finally: proceed.set()

    def test_failed_second_pwm_write_releases_first_axis_and_control(self):
        self.arm_camera()
        original_write = self.app.lamp.write
        first_enabled = []

        def fail_tilt(axis, value):
            if axis == 1:
                first_enabled.append(self.enabled()[0])
                raise OSError("injected tilt PWM failure")
            original_write(axis, value)

        with patch.object(self.app.lamp, "write", side_effect=fail_tilt):
            self.assertEqual(self.send("lamp_sync", mode="parallel"), 200)
            fixtures.until(lambda: self.app.owner is None and self.enabled() == ["0", "0"])
            fixtures.until(lambda: not self.app.snapshot("pc")["stop_pending"])
            self.assertEqual(first_enabled, ["1"])
            self.assertEqual(self.sync()["mode"], "off")
            self.assertIn("tilt PWM", self.sync()["note"])

    def test_pending_enable_cannot_survive_a_camera_stop_and_newer_camera_move(self):
        self.arm_camera()
        entered,proceed=threading.Event(),threading.Event()
        result=[]
        def blocked(_dt):
            entered.set()
            proceed.wait(3)
        with patch.object(self.app.lamp,"tick",side_effect=blocked):
            try:
                self.assertTrue(entered.wait(.5))
                seq=self.seq+1;self.seq=seq
                job=threading.Thread(target=lambda:result.append(self.command(self.app,self.lease,seq,"lamp_sync",mode="parallel")[0]))
                job.start()
                fixtures.until(lambda:self.app.seq==seq)
                self.assertEqual(self.send("head_stop",head="camera"),200)
                self.arm_camera()
                proceed.set();job.join(1.5)
                self.assertEqual(result,[409])
                self.assertEqual(self.enabled(),["0","0"])
            finally: proceed.set()

    def test_local_global_stops_and_handoff_clear_sync_without_rearming(self):
        for action in ("off","lamp","camera","global","release","expiry"):
            with self.subTest(action=action):
                self.arm_camera()
                self.assertEqual(self.send("lamp_sync",mode="parallel"),200)
                fixtures.until(lambda:self.enabled()==["1","1"])
                if action=="off":
                    self.assertEqual(self.send("lamp_sync",mode="off"),200)
                    self.assertTrue(self.app.camera.board.has_output)
                elif action in ("camera","lamp"):
                    self.assertEqual(self.send("head_stop",head=action),200)
                else:
                    if action=="global":self.app.halt()
                    elif action=="release":self.app.release("pc",{"lease":self.lease})
                    else:self.app.expire(self.app.last_seen+control.LEASE_SECONDS+.01)
                    self.lease=self.app.claim("pc")
                    self.seq=0
                self.assertEqual(self.enabled(),["0","0"])
                self.assertEqual(self.sync()["mode"],"off")
