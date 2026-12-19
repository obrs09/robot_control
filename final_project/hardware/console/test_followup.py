"""Workstation regressions for the actuator references and optional camera services."""
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import test_controls as fixtures
import devices
import gimbal_runtime
import numpy as np
import v4l2_frames
import vision


class HeadTests(unittest.TestCase):
    def test_head_uses_adjustable_person_confidence(self):
        head,board,_=self.board([False,False])
        head.start_follow()
        row=dict(fresh=True,target="person",width=1152,height=648,
                 people=[dict(box=[790,190,990,525],score=.38)])
        with patch.object(devices.time,"monotonic",return_value=10.):
            head.track(dict(row,sequence=1,capture=9.7))
            self.assertIn("置信度",head.track_reason)
            head.track(dict(row,sequence=2,capture=9.8,person_percent=35))
            self.assertEqual(head.offset[0],314.)

    def test_two_reliable_bodies_use_highest_score_for_gimbal(self):
        head,board,_=self.board([False,False])
        head.start_follow()
        people=[dict(box=[0,100,100,560],score=.71),dict(box=[790,190,990,525],score=.85)]
        with patch.object(devices.time,"monotonic",return_value=10.):
            head.track(dict(fresh=True,width=1152,height=648,people=people,capture=9.9,sequence=1))
        self.assertEqual(head.offset[0],314.)

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        state = patch.dict(os.environ, XDG_STATE_HOME=directory.name)
        state.start()
        self.addCleanup(state.stop)

    def board(self, known):
        board = Mock()
        board.position = np.array([15.,25.])
        board.limits = np.array([180.,105.])
        board.enabled = np.array([True,True])
        board.known = np.array(known)
        board.pan_scale, board.pan_zero = 8.3, 90.
        board.has_output = False
        board.fd = os.open(os.devnull,os.O_RDONLY)
        board.release.side_effect = lambda: os.close(board.fd)
        calls = []
        def enable():
            calls.append([float(v) if en else None for v,en in zip(board.position,board.enabled)])
            board.has_output = True
        board.enable.side_effect = enable
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        for replace in (patch.object(devices,"Waveshare",return_value=board),
                        patch.object(devices,"DIRECTORY",Path(root.name))):
            replace.start()
            self.addCleanup(replace.stop)
        head = devices.CameraHead()
        self.addCleanup(head.stop)
        return head, board, calls

    def test_first_manual_pulse_uses_only_selected_axis_and_parked_position(self):
        head,board,calls = self.board([True,True])
        head.set(0,0)
        self.assertEqual(calls,[[15.,None]])
        self.assertEqual(head.goal.tolist(),[90.,25.])
        self.assertEqual(head.state(False)["enabled"],[True,False])
        board.move.assert_not_called()

    def test_follow_waits_for_fresh_observation_before_enabling_parked_axes(self):
        head,_,calls = self.board([True,True])
        head.start_follow()
        head.track({"fresh":False})
        self.assertEqual(calls,[])
        record=dict(fresh=True,width=1152,height=648,people=[dict(box=[500,270,650,450],score=.8)],
                    sequence=5,capture=12.)
        with patch.object(devices.time,"monotonic",return_value=11.): head.track(record)
        self.assertEqual(calls,[])
        with patch.object(devices.time,"monotonic",return_value=12.1): head.track(record)
        self.assertEqual(calls,[[15.,25.]])

    def test_cold_camera_first_pulse_is_selected_target_on_only_one_axis(self):
        head,board,calls = self.board([False,False])
        self.assertEqual(head.state(False)["position"], [None,None])
        self.assertEqual(calls, [])
        head.set(1, -20)
        self.assertEqual(calls, [[None,head.raw(1,-20)]])
        self.assertEqual(head.state(False)["position"], [None,-20])
        head.set(1, -10)
        self.assertEqual(len(calls), 1)
        head.tick(.02)
        self.assertLess(float(board.move.call_args.args[0][1]), head.raw(1,-10))

    def test_center_validates_both_and_only_seeds_the_unknown_axis(self):
        head,_,calls = self.board([True,False])
        head.center()
        self.assertEqual(calls, [[15.,head.raw(1,0)]])

    def test_reboot_parked_target_is_a_hint_and_never_an_extra_first_pulse(self):
        head,_,calls = self.board([False,False])
        head.set(0, -30)
        head.set(0, 70)  # Still queued when released.
        head.stop()
        other,_,new_calls = self.board([False,False])
        status = other.state(False)
        self.assertEqual(status["position"], [None,None])
        self.assertEqual(status["parked"], [-30,None])
        self.assertEqual(new_calls, [])
        other.set(0, 20)
        self.assertEqual(new_calls, [[other.raw(0,20),None]])

    def test_cold_follow_only_moves_an_axis_that_needs_a_fresh_correction(self):
        head,board,calls = self.board([False,False])
        head.start_follow()
        target = dict(box=[500,240,652,450],score=.9,pitch_anchor_y=324)
        def frame(seq):
            with patch.object(devices.time,"monotonic",return_value=10+seq*.2):
                head.track(dict(fresh=True,width=1152,height=648,people=[target],
                                capture=10+seq*.2,sequence=seq))
        head.track({"fresh":False})
        frame(1); frame(2)
        self.assertEqual(calls, [])
        target["box"] = [930,240,1100,450]
        for seq in (3,4,5,6): frame(seq)
        self.assertEqual(len(calls), 1)
        self.assertIsNone(calls[0][1])
        self.assertNotEqual(calls[0][0], head.raw(0,0))
        self.assertEqual(board.enabled.tolist(), [True,False])
        self.assertGreater(head.controller.settled_after, 12.)

    def test_repolling_a_cached_frame_between_two_timely_results_preserves_confirmation(self):
        head,board,_ = self.board([False,False])
        head.start_follow()
        row = dict(fresh=True,width=1152,height=648,people=[dict(box=[790,190,990,525],score=.85)])
        with patch.object(devices.time,"monotonic") as now:
            # Results arrive about 0.68 s after exposure, every 0.42 s on the Pi.
            # The watchdog polls the last result at 40 Hz between those arrivals.
            for i in range(4):
                capture=100.+i*.42
                packet=dict(row,sequence=5+i,capture=capture)
                for age in (.68,.82,.96,1.075):
                    now.return_value=capture+age
                    head.track(packet)
        self.assertTrue(board.move.called)

    def test_low_score_extra_box_does_not_hide_a_reliable_target(self):
        head,board,_ = self.board([False,False])
        head.start_follow()
        reliable=dict(box=[790,190,990,525],score=.85)
        noise=dict(box=[14,140,100,420],score=.33)
        with patch.object(devices.time,"monotonic") as now:
            for i in range(3):
                now.return_value=100.+i*.3
                head.track(dict(fresh=True,width=1152,height=648,people=[noise,reliable],
                                capture=now.return_value-.18,sequence=i+1))
        self.assertTrue(board.move.called)

    def test_face_follow_centers_face_and_holds_for_missing_or_ambiguous_faces(self):
        head,board,_ = self.board([False,False])
        head.start_follow()
        face = dict(box=[750,224,920,424],score=.92)
        person = dict(box=[100,10,430,600],score=.99)
        def frame(seq,faces):
            with patch.object(devices.time,"monotonic",return_value=50.+seq*.3):
                head.track(dict(fresh=True,width=1152,height=648,target="face",people=[person],faces=faces,
                                sequence=seq,capture=49.8+seq*.3))
        frame(1,[]); frame(2,[face,dict(face,box=[10,100,180,300])])
        board.move.assert_not_called()
        self.assertIn("多个",head.track_reason)
        frame(3,[face]); frame(4,[face])
        self.assertEqual(head.offset,[259.,0.])
        self.assertEqual(board.enabled.tolist(),[True,False])
        self.assertEqual(board.move.call_count,1)
        frame(5,[])
        self.assertEqual(board.move.call_count,1)
        self.assertIsNone(head.offset)
        self.assertIn("人脸",head.track_reason)

    def test_distance_follow_uses_box_center_even_when_pose_fields_exist(self):
        head, _, _ = self.board([True,True])
        head.start_follow()
        person = dict(box=[420,160,710,610], score=.95, pitch_anchor_y=220, pitch_source="shoulders",
                      follow_points=[[566,220],[571,570]])
        for seq, full_body, offset in [(1,False,-104.), (2,True,61.)]:
            with patch.object(devices.time,"monotonic",return_value=10.+seq*.3):
                head.track(dict(fresh=True,width=1152,height=648,people=[person],
                                sequence=seq,capture=10.+seq*.3),full_body=full_body)
            self.assertEqual(head.offset[1],offset)

    def test_bad_hint_or_different_geometry_cannot_supply_a_starting_angle(self):
        limits = [[-30,30],[-15,15]]
        def memory(geometry):
            return devices.ParkedAngles("fixture",geometry,limits)
        cache = memory("original")
        cache.commanded.update((0,1))
        cache.save([12,-8])
        self.assertEqual(memory("original").angles, [12,-8])
        self.assertEqual(memory("remounted").angles, [None,None])
        cache.path.write_text('{"geometry":"original","angles":[29,80]}')
        self.assertEqual(memory("original").angles, [29,None])
        cache.path.write_text('{"angles":')
        self.assertEqual(memory("original").angles, [None,None])

    def test_locked_tilt_does_not_prevent_cold_pan_or_allow_center(self):
        layout = json.loads(devices.RANGE_FILE.read_text())
        layout["operator_tilt_hold"] = True
        path = Path(os.environ["XDG_STATE_HOME"])/"geometry.json"
        path.write_text(json.dumps(layout))
        with patch.object(devices, "RANGE_FILE", path):
            head,board,calls = self.board([False,False])
        board.limits[1] = 0
        self.assertEqual(json.loads(json.dumps(head.state(False)))["available_axes"], [True,False])
        head.set(0,10)
        with self.assertRaisesRegex(ValueError,"限位"): head.center()
        self.assertEqual(calls, [[head.raw(0,10),None]])

    def test_failed_first_camera_pulse_leaves_no_claim_of_position(self):
        head,board,_ = self.board([False,False])
        board.enable.side_effect = OSError("simulated I2C error")
        with self.assertRaises(OSError): head.set(0, 15)
        self.assertEqual(head.state(False)["position"], [None,None])
        head.stop()
        self.assertEqual(head.state(False)["parked"], [None,None])

    def test_mount_limits_cover_start_and_target_before_the_first_pulse(self):
        for start, target_action in ((40., "follow"), (25., "center")):
            with self.subTest(action=target_action):
                head, board, calls = self.board([True, True])
                board.limits[1] = 30.  # The ribbon restricts the measured optical range.
                board.position[1] = start
                with self.assertRaisesRegex(ValueError, "限位"):
                    if target_action == "follow":
                        head.start_follow()
                    else:
                        head.center()
                self.assertEqual(calls, [])
                self.assertIsNone(head.lock_file)

    def test_follow_respects_narrower_measured_limits_on_both_axes(self):
        head, board, _ = self.board([True, True])
        head.raw_bounds[:] = [[14., 16.], [24., 26.]]
        head.start_follow()
        record = dict(fresh=True, width=1152, height=648,
                      people=[dict(box=[0, 0, 150, 180], score=.8)])
        for seq in (1, 2, 3):
            with patch.object(devices.time, "monotonic", return_value=seq*.2):
                head.track(dict(record, sequence=seq, capture=seq*.2))
        board.move.assert_called()
        target = board.move.call_args.args[0]
        self.assertTrue(np.all(target >= [14., 24.]))
        self.assertTrue(np.all(target <= [16., 26.]))

    def test_park_record_requires_disabled_matching_counter_for_each_axis(self):
        board = gimbal_runtime.Waveshare.__new__(gimbal_runtime.Waveshare)
        board.limits=np.array([180.,105.]); board.position=np.zeros(2);board.known=np.zeros(2,dtype=bool)
        with tempfile.TemporaryDirectory() as td:
            record=Path(td)/"park.json"
            record.write_text(json.dumps({"active":False,"axes":[15.,25.]}))
            pan,tilt=[board.ticks(a) for a in (15.,25.)]
            regs={13:16|(pan>>8),12:pan&255,9:16|(tilt>>8),8:tilt&255}
            board.read=regs.__getitem__
            with patch.object(gimbal_runtime,"VIEW_FILE",record):
                board.restore()
                self.assertEqual(board.position.tolist(),[15.,25.])
                regs[9]=0; board.known[:]=False; board.restore()
                self.assertEqual(board.known.tolist(),[True,False])
                board.limits[1] = 105.
                record.write_text(json.dumps({"active": False, "axes": [15., 90.]}))
                regs[9], regs[8] = 0x10, board.ticks(90.) & 255
                board.known[:] = False
                board.restore()
                self.assertFalse(board.known[1])

    def test_lamp_calibrated_first_pulse_and_unknown_axis(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td)
            limits=root/"lamp.json"
            limits.write_text(json.dumps({k:{"degrees":[-70,80],"pulse_us":[750,1400,2200]} for k in ("pan","tilt")}))
            paths=[root/"pan",root/"tilt"]
            for p in paths:
                p.mkdir(); (p/"enable").write_text("0"); (p/"duty_cycle").write_text("0")
            with patch.object(devices,"LAMP_RANGE",limits),patch.object(devices,"pwm_channels",return_value=paths):
                lamp=devices.LightHead()
                self.assertEqual(lamp.state()["position"], [None,None])
                lamp.set(0,10)
                self.assertEqual((paths[0]/"duty_cycle").read_text(),"1500000")
                self.assertEqual((paths[1]/"duty_cycle").read_text(),"0")
                self.assertEqual((paths[1]/"enable").read_text(),"0")
                lamp.stop()
                rebooted=devices.LightHead()
                self.assertEqual(rebooted.state()["position"], [None,None])
                self.assertEqual(rebooted.state()["parked"], [10,None])
                lamp.reference(0,-35)
                self.assertEqual((paths[0]/"enable").read_text(),"0")
                lamp.set(0,25)
                self.assertEqual((paths[0]/"duty_cycle").read_text(),"1075000")
                self.assertEqual((paths[1]/"enable").read_text(),"0")
                with self.assertRaises(ValueError): lamp.set(0,81)
                lamp.stop()


class ColdConsoleTests(fixtures.IsolatedConsole):
    def test_target_select_requires_owner_and_only_continues_an_existing_follow(self):
        app=self.console()
        v=app.vision
        v.mode,v.target="live","person"
        def change(mode,target=None):
            v.mode=mode
            if target is not None: v.target=target
        v.change.side_effect=change
        lease=app.claim("pc")
        self.assertEqual(self.command(app,"expired",1,"vision_target",target="face")[0],409)
        self.assertEqual(self.command(app,lease,1,"vision_target",target="face")[0],200)
        self.assertEqual((v.mode,v.target),("detect","face"))
        app.camera.start_follow.assert_not_called()
        self.assertEqual(self.command(app,lease,2,"vision",mode="follow")[0],200)
        self.assertEqual(self.command(app,lease,3,"vision_target",target="person")[0],200)
        self.assertEqual((v.mode,v.target),("follow","person"))
        self.assertEqual(app.camera.start_follow.call_count,2)
        self.assertEqual(self.command(app,lease,4,"head_stop",head="camera")[0],200)
        self.assertEqual(self.command(app,lease,5,"vision_target",target="face")[0],200)
        self.assertEqual((v.mode,v.target),("detect","face"))
        self.assertEqual(app.camera.start_follow.call_count,2)
        self.assertEqual(self.command(app,lease,6,"vision_target",target="invalid")[0],400)
        self.assertEqual(self.command(app,lease,7,"vision",mode="follow")[0],200)
        app.release("pc",{"lease":lease})
        self.assertEqual((v.mode,v.target),("detect","face"))

    def test_claim_status_and_first_commands_using_registers_and_pwm_files(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            paths = [root/"pan", root/"tilt"]
            for path in paths:
                path.mkdir()
                for attr in ("enable", "duty_cycle"): (path/attr).write_text("0")
            # Exercise the actual PCA9685 enable, pulse and release code against registers.
            board = gimbal_runtime.Waveshare.__new__(gimbal_runtime.Waveshare)
            board.position = np.zeros(2)
            board.limits = np.array([180.,105.])
            board.enabled = np.ones(2,dtype=bool)
            board.known = np.zeros(2,dtype=bool)
            board.pan_zero, board.pitch_map, board.has_output = 90., None, False
            board.tracking_state = None
            registers = {0:0x20, 1:4, 0xfe:121, 9:0x10, 13:0x10}
            pulses=[]
            def write(reg,*values):
                registers.update({reg+i:v for i,v in enumerate(values)})
                if len(values)==4: pulses.append((reg,values))
            board.write, board.read = write, registers.__getitem__
            with (patch.dict(os.environ,XDG_STATE_HOME=td),
                  patch.object(devices,"LAMP_RANGE",root/"lamp.json"),
                  patch.object(devices,"pwm_channels",return_value=paths),
                  patch.object(devices,"DIRECTORY",root),
                  patch.object(gimbal_runtime,"VIEW_FILE",root/"park.json"),
                  patch.object(devices,"Waveshare",return_value=board) as open_board):
                camera,lamp = devices.CameraHead(),devices.LightHead()
                with patch.object(camera,"ready",return_value=True):
                    app = self.console(CameraHead=camera,LightHead=lamp)
                    try:
                        app.snapshot("viewer")
                        lease = app.claim("pc")
                        open_board.assert_not_called()
                        self.assertEqual(pulses, [])
                        self.assertEqual([(p/"enable").read_text() for p in paths], ["0","0"])
                        board.fd = os.open(os.devnull,os.O_RDONLY)
                        self.assertEqual(self.command(app,lease,1,"head",head="camera",axis="pan",degrees=20)[0],200)
                        self.assertEqual(len(pulses),1)
                        reg,values=pulses[0]
                        self.assertEqual((reg,values[2]|(values[3]<<8)),(10,board.ticks(110)))
                        self.assertTrue(registers[9]&0x10)
                        self.assertEqual(self.command(app,lease,2,"head",head="lamp",axis="tilt",degrees=-45)[0],200)
                        self.assertEqual([(p/"duty_cycle").read_text() for p in paths], ["0","1000000"])
                        self.assertEqual([(p/"enable").read_text() for p in paths], ["0","1"])
                        self.assertEqual(self.post(app,"release",{"lease":lease})[0],200)
                        self.assertTrue(all(registers[reg]&0x10 for reg in (9,13)))
                        self.assertEqual([(p/"enable").read_text() for p in paths], ["0","0"])
                    finally: app.close()


class LiftReferenceTests(fixtures.IsolatedConsole):
    def test_unpowered_run_cannot_supply_reference_for_next_target_or_restart(self):
        lift,_=self.virtual_lift()
        with patch.object(devices.time,"monotonic",return_value=100.):
            lift.zero(); lift.go(70)
        with patch.object(devices.time,"monotonic",return_value=105.):
            lift.tick(105.)
            self.assertEqual(lift.position,70)  # No movement feedback was supplied.
            self.assertFalse(lift.state()["can_target"])
            with self.assertRaises(ValueError): lift.go(100)
            restored=devices.Lift()
            self.assertEqual(restored.position,70)
            with self.assertRaises(ValueError): restored.go(90)
            restored.reference(12)
            self.assertTrue(restored.state()["can_target"])
            restored.reference(None)
            self.assertIsNone(restored.position)
            restored.close()

    def test_abnormal_full_stroke_and_unknown_old_cache(self):
        lift,_=self.virtual_lift()
        lift.zero(); lift.jog(1)
        lift.tick(lift.began+18)
        self.assertIsNone(lift.position)
        with self.assertRaises(ValueError): lift.go(30)
        lift.cache.write_text('{"moving":false,"mm":25}')
        self.assertFalse(devices.Lift().state()["can_target"])


class VisionTests(unittest.TestCase):
    @unittest.skipUnless((fixtures.source_camera / "results/20261120/person-live.jpg").is_file(),
                         "Optional local camera photo is not distributed")
    def test_preview_reads_both_cutoffs_per_exposure_without_restarting(self):
        import cv2
        import person_preview as preview
        photo=Path(__file__).resolve().parents[1]/"camera_live/results/20261120/person-live.jpg"
        image=cv2.imread(str(photo))
        detector,_=preview.make_detector("person",tracking=True,boxes_only=True)
        frames=[]
        with tempfile.TemporaryDirectory() as td,patch.dict(os.environ,LIGHTING_PERSON_CONFIDENCE_FILE=str(Path(td)/"p.json")), \
                patch.object(preview,"make_detector",return_value=(detector,None)), \
                patch.object(preview,"latest",dict(frames=0,with_person=0)),patch.object(preview,"picture",None), \
                patch.object(preview,"annotate"),patch.object(preview,"stop") as stop:
            def next_frame(previous=None):
                if preview.latest["frames"]:
                    frames.append(preview.latest)
                i=len(frames)
                d,p=[(100,100),(10,100),(10,20)][i]
                (Path(td)/"p.json").write_text(json.dumps(dict(detector_percent=d,person_percent=p)))
                return i+1,float(i+1),image.copy(),"fixture"
            stop.is_set.side_effect=[False,False,False,True]
            with patch.object(preview,"fetch_frame",side_effect=next_frame):
                preview.detect_loop(tracking=True,boxes_only=True)
            frames.append(preview.latest)
        self.assertEqual(frames[0]["people"],[])
        self.assertGreater(frames[0]["best_person_score"],.2)
        self.assertTrue(frames[1]["people"])
        self.assertFalse(any(p.get("selected") for p in frames[1]["people"]))
        self.assertEqual(sum(bool(p.get("selected")) for p in frames[2]["people"]),1)

    def test_live_detector_applies_cutoff_before_nms_and_keeps_raw_person_max(self):
        import person_preview
        from lighting_person_detection.detector import PersonDetector
        d=PersonDetector.__new__(PersonDetector)
        d.net=Mock()
        d.grids=np.array([[4,4],[10,10]])
        d.strides=np.full((2,1),8)
        output=np.zeros((2,85),dtype=np.float32)
        output[0,4:6]=[.5,.4]  # 20% person
        output[1,4:7]=[1.,.8,.9]  # higher score but a different class
        d.net.forward.return_value=output
        image=np.zeros((416,416,3),dtype=np.uint8)
        self.assertEqual(d.detect(image),[])
        self.assertAlmostEqual(d.best_person_score,.2)
        people=d.detect(image,score_threshold=.15)
        self.assertEqual(len(people),1)
        person_preview.locate_primary(None,image,people,30)
        self.assertNotIn("selected",people[0])
        person_preview.locate_primary(None,image,people,20)
        self.assertTrue(people[0]["selected"])
        self.assertEqual(d.detect(image),[])
        output[0,6]=.95
        self.assertEqual(d.detect(image,score_threshold=.01),[])
        self.assertIsNone(d.best_person_score)

    def test_low_thresholds_migrate_together_and_preserve_filtered_scores(self):
        import person_preview
        with tempfile.TemporaryDirectory() as td,patch("vision.threading.Thread.start"), \
                patch.object(vision,"PERSON_SETTING",Path(td)/"percent.json"), \
                patch.dict(os.environ,LIGHTING_PERSON_CONFIDENCE_FILE=str(vision.PERSON_SETTING)):
            vision.PERSON_SETTING.write_text("30")
            self.assertEqual(person_preview.person_thresholds(),(30,30))
            v=vision.Vision()
            self.assertEqual((v.detector_percent,v.person_percent),(30,30))
            v.change("detect")
            with vision.prepare_person_percent(20,12) as tmp:
                v.apply_person_percent(20,tmp,12)
            self.assertEqual(person_preview.person_thresholds(),(12,20))
            fresh=vision.Vision()
            self.assertEqual((fresh.detector_percent,fresh.person_percent),(12,20))
            v.model=dict(fresh=True,capture=vision.time.monotonic(),people=[],best_person_score=.07)
            self.assertEqual(v.state()["best_person_score"],.07)
            self.assertIsNone(v.state()["selected_score"])
            v.model.update(people=[dict(score=.38)],best_person_score=.91,background_rejected=1)
            state=v.state()
            self.assertEqual((state["people"],state["background_rejected"]),(1,1))
            self.assertEqual((state["candidate_score"],state["best_person_score"]),(.38,.91))
            self.assertEqual(v.observation()["background_rejected"],1)
            vision.PERSON_SETTING.write_text('{"detector_percent":21,"person_percent":20}')
            self.assertEqual(person_preview.person_thresholds(),(30,45))
            self.assertEqual(vision.Vision().person_percent,45)

    def test_threshold_saved_and_reported_even_below_selection(self):
        import person_preview
        with tempfile.TemporaryDirectory() as td,patch("vision.threading.Thread.start"), \
                patch.object(vision,"PERSON_SETTING",Path(td)/"percent.json"), \
                patch.dict(os.environ,LIGHTING_PERSON_CONFIDENCE_FILE=str(vision.PERSON_SETTING)):
            v=vision.Vision()
            v.change("detect")
            self.assertEqual(v.state()["person_percent"],45)
            row=dict(fresh=True,capture=vision.time.monotonic(),people=[dict(score=.38)])
            v.model=row
            self.assertEqual(v.state()["best_person_score"],.38)
            self.assertIsNone(v.state()["selected_score"])
            with vision.prepare_person_percent(35) as tmp:
                v.apply_person_percent(35,tmp)
            self.assertFalse(v.observation())
            v.model=dict(row,capture=vision.time.monotonic())
            self.assertEqual(v.observation()["person_percent"],35)
            self.assertEqual(v.state()["selected_score"],.38)
            self.assertEqual(vision.Vision().person_percent,35)
            self.assertEqual(person_preview.person_thresholds(),(30,35))
            person_preview.locate_primary(None,None,row["people"],person_preview.person_thresholds()[1])
            self.assertTrue(row["people"][0]["selected"])
            vision.PERSON_SETTING.write_text("false")
            self.assertEqual(vision.Vision().person_percent,45)
            self.assertEqual(person_preview.person_thresholds(),(30,45))

    def test_box_tracking_launches_without_pose_model(self):
        with patch("vision.threading.Thread.start"):
            v=vision.Vision()
        v.change("follow","person")
        v.set_box_follow(True)
        with patch.object(vision,"camera_json",side_effect=OSError),patch("vision.subprocess.Popen") as launch, \
                patch.object(v.quit,"wait",side_effect=lambda _:v.quit.set()),patch.object(v,"stop_child"):
            v.run()
        self.assertEqual(launch.call_args.args[0][-2:],["--tracking","--boxes-only"])
        v.set_box_follow(False)
        self.assertFalse(v.box_follow)

    def test_follow_detector_does_not_load_pose_model_in_box_mode(self):
        from person_preview import make_detector
        with patch.dict(sys.modules,{"pose_anchor":Mock()}):
            detector,pose=make_detector("person",tracking=True,boxes_only=True)
        self.assertIsNone(pose)
        self.assertEqual(detector.size,288)

    def test_pose_only_runs_on_highest_scoring_body(self):
        from person_preview import locate_primary
        pose=Mock()
        candidates=[dict(score=.66),dict(score=.91),dict(score=.8)]
        locate_primary(pose,None,candidates)
        pose.locate.assert_called_once_with(None,candidates[1])

    @unittest.skipUnless((fixtures.source_camera / "results/20261120/person-live.jpg").is_file(),
                         "Optional local camera photo is not distributed")
    def test_tracking_input_maps_to_full_frame_and_does_not_change_detector_default(self):
        import cv2
        from person_preview import make_detector
        photo=Path(__file__).resolve().parents[1]/"camera_live/results/20261120/person-live.jpg"
        image=cv2.imread(str(photo))
        fast,_=make_detector("person",tracking=True)
        regular,_=make_detector("person")
        self.assertEqual((fast.size,regular.size),(288,416))
        first=[p for p in fast.detect(image) if p["score"]>=.45]
        self.assertEqual(len(first),1)
        self.assertEqual(fast.detect(np.zeros_like(image)),[])
        self.assertLess(abs(sum(first[0]["box"][::2])-sum(regular.detect(image)[0]["box"][::2])),100)

    @unittest.skipUnless((fixtures.source_camera / "results/20261120/person-live.jpg").is_file(),
                         "Optional local camera photo is not distributed")
    def test_face_detection_without_person_model_on_project_photo_and_empty_frame(self):
        import cv2
        from person_preview import make_detector
        photo=Path(__file__).resolve().parents[1]/"camera_live/results/20261120/person-live.jpg"
        image=cv2.imread(str(photo))
        with patch.dict(sys.modules,{"lighting_person_detection.detector":None,"pose_anchor":None}):
            net,pose=make_detector("face")
        self.assertIsNone(pose)
        faces=net.detect(image)
        self.assertEqual(len(faces),1)
        old=faces[0]["box"]
        self.assertGreater(faces[0]["score"],.8)
        shift=np.float32([[1,0,170],[0,1,-18]])
        moved=net.detect(cv2.warpAffine(image,shift,(image.shape[1],image.shape[0])))
        self.assertEqual(len(moved),1)
        np.testing.assert_allclose(np.array(moved[0]["box"])-old,[170,-18,170,-18],atol=18)
        self.assertEqual(net.detect(np.zeros_like(image)),[])

    def test_switch_discards_previous_worker_result_and_frames_exposed_before_selection(self):
        with patch("vision.threading.Thread.start"):
            v=vision.Vision()
        v.change("follow","face")
        def cycle(observe):
            def service(name,wanted):
                if name != "face_preview" or not wanted: return {},""
                return observe(),""
            v.quit.clear()
            with patch.object(v,"service",side_effect=service),patch.object(v.quit,"wait",side_effect=lambda _:v.quit.set()):
                v.run()
        def row(kind="face",capture=None):
            return dict(target=kind,fresh=True,capture=vision.time.monotonic() if capture is None else capture,
                        sequence=7,frames=5,faces=[{"score":.93}],people=[])
        def switch_twice():
            v.change("follow","person");v.change("follow","face")
            return row()
        cycle(switch_twice)
        self.assertFalse(v.observation())
        cycle(lambda:row(capture=v.since-.1))
        self.assertFalse(v.observation())
        cycle(lambda:row("person"))
        self.assertFalse(v.observation())
        self.assertIn("不同",v.state()["error"])
        cycle(row)
        self.assertEqual(v.stream_port(),vision.FACE)
        self.assertEqual(v.state()["faces"],1)
        self.assertIsNone(v.state()["people"])
        v.change("detect")
        self.assertEqual(v.target,"face")
        self.assertFalse(v.observation())
        v.change("detect","person")
        self.assertEqual(v.stream_port(),vision.MODEL)

    def test_rollout_can_restore_preview_but_never_start_follow_on_boot(self):
        for request,expected in (("live","live"),("detect","detect"),("follow","off"),("","off")):
            with patch.dict(os.environ,LIGHTING_INITIAL_VIEW=request),patch("vision.threading.Thread.start"):
                v=vision.Vision()
                self.assertEqual(v.mode,expected)

    def test_face_worker_uses_its_own_loopback_port_and_correct_script(self):
        with patch("vision.threading.Thread.start"):
            v=vision.Vision()
        with patch.object(vision,"camera_json",side_effect=OSError) as read,patch("vision.subprocess.Popen") as launch:
            v.service("face_preview",True)
        read.assert_called_once_with(vision.FACE)
        self.assertEqual(launch.call_args.args[0][-5:],[str(vision.CAMERA/"person_preview.py"),"--target","face","--port",str(vision.FACE)])

    def test_damaged_mount_calibration_disables_camera_without_opening_board(self):
        with tempfile.TemporaryDirectory() as td:
            path=Path(td)/"geometry.json"
            path.write_text('{"limits":[180,105]}')
            with patch.object(devices,"RANGE_FILE",path),patch.object(devices,"Waveshare") as board:
                head=devices.CameraHead()
                self.assertFalse(head.state()["ready"])
                with self.assertRaisesRegex(ValueError,"标定"): head.start_follow()
                head.stop()
                board.assert_not_called()

    @unittest.skipUnless((fixtures.source_camera / "results/20261120/person-live.jpg").is_file(),
                         "Optional local camera photo is not distributed")
    def test_detector_in_clean_directory_without_simulation_settings(self):
        project=Path(__file__).resolve().parents[2]
        source=project/"stage_08a_person_detection"
        photo=project/"hardware/camera_live/results/20261120/person-live.jpg"
        with tempfile.TemporaryDirectory() as td:
            root=Path(td)
            for relative in ("lighting_person_detection/__init__.py","lighting_person_detection/detector.py",
                             "lighting_person_detection/detector_config.py","config/detector.json",
                             "config/weights.sha256","assets/weights/yolox_nano.onnx"):
                target=root/relative;target.parent.mkdir(parents=True,exist_ok=True)
                shutil.copyfile(source/relative,target)
            script = """import os,sys,cv2,numpy as np
sys.path.insert(0,os.getcwd())
from lighting_person_detection.detector import PersonDetector
detector=PersonDetector()
assert len(detector.detect(cv2.imread(sys.argv[1])))==1
assert detector.detect(np.zeros((648,1152,3),dtype=np.uint8))==[]
assert 'lighting_person_detection.config' not in sys.modules
"""
            subprocess.run([sys.executable,"-I","-B","-c",script,str(photo)],cwd=root,check=True,timeout=30)

    def test_owned_stalled_process_restarts_with_cooldown_external_process_is_kept(self):
        for name,seqkey,stampkey in (("preview","frame","capture_monotonic"),("person_preview","sequence","capture")):
            with self.subTest(name=name):
                v=vision.Vision.__new__(vision.Vision)
                proc=Mock(); proc.poll.return_value=None
                v.children={name:proc}; v.last_launch={name:90.}; v.progress={name:(5,98.,100.)}
                now=101.
                with patch.object(vision,"camera_json",return_value={seqkey:5,stampkey:now}) as status, \
                     patch.object(vision.time,"monotonic") as clock, patch.object(vision.os,"killpg") as kill, \
                     patch.object(vision.subprocess,"Popen") as launch:
                    clock.return_value=now; v.service(name,True); kill.assert_not_called()
                    clock.return_value=100+vision.STALL_SECONDS[name]+.1
                    v.service(name,True); kill.assert_called_once(); self.assertNotIn(name,v.children)
                    status.side_effect=OSError()
                    v.service(name,True); launch.assert_not_called()
                    clock.return_value+=vision.RETRY_SECONDS+.1
                    v.service(name,True); launch.assert_called_once()
                    v.children.clear();status.side_effect=None; clock.return_value+=30
                    v.service(name,True); self.assertEqual(kill.call_count,1)

    def test_latest_buffer_uses_driver_exposure_and_discards_stale_and_unknown_clocks(self):
        stream=v4l2_frames.RawCapture.__new__(v4l2_frames.RawCapture)
        stream.fd,stream.period,stream.stride,stream.height=42,.07,2,1
        stream.last_stamp=-float("inf")
        stream.maps=[b"aa",b"bb",b"cc"]
        def run(samples):
            remaining=iter(enumerate(samples)); queued=[]
            def ioctl(_fd,request,b):
                if request==0xc058560f: queued.append(b.index);return
                idx,(sec,usec,flags)=next(remaining)
                b.index,b.used,b.sec,b.usec,b.flags=idx,2,sec,usec,flags
            with patch.object(v4l2_frames.select,"select",return_value=([42],[],[])), \
                 patch.object(v4l2_frames.fcntl,"ioctl",side_effect=ioctl),patch.object(v4l2_frames.time,"monotonic",return_value=10.):
                value=stream.latest()
            self.assertEqual(queued,[0,1,2])
            return value
        self.assertEqual(run([(7,0,0x2000),(9,810000,0x12000),(9,930000,0)]),(9.81,b"bb"))
        stamp,frame=run([(9,810000,0x12000),(9,960000,0x2000),(10,20000,0x12000)])
        self.assertEqual(frame,b"bb");self.assertAlmostEqual(stamp,9.89)
        self.assertIsNone(run([(9,800000,0x12000),(9,700000,0x12000),(9,870000,0x12000)]))
        self.assertIsNone(run([(3,0,0x2000),(9,930000,0),(10,0,0x2040)]))
        self.assertIsNone(run([(10,0,0x22000),(10,0,0x42000),(10,0,0x62000)]))

    def test_missing_model_or_calibration_only_disables_affected_modes(self):
        with tempfile.TemporaryDirectory() as td,patch.object(Path,"home",return_value=Path(td)/"home"):
            root=Path(td); cam=root/"hardware/camera_live";cam.mkdir(parents=True)
            for name in ("preview.py","latest_frame.py","person_track.py","v4l2_frames.py","gimbal_runtime.py","person_preview.py"):
                (cam/name).touch()
            stage=root/"stage_08a_person_detection"
            for name in ("lighting_person_detection/detector.py","lighting_person_detection/detector_config.py",
                         "config/detector.json","config/weights.sha256","assets/weights/yolox_nano.onnx"):
                p=stage/name;p.parent.mkdir(parents=True,exist_ok=True);p.touch()
            self.assertEqual(set(vision.unavailable_modes(cam)),{"follow"})
            (cam/"gimbal-range.json").touch()
            (stage/"assets/weights/yolox_nano.onnx").unlink()
            self.assertEqual(set(vision.unavailable_modes(cam)),{"detect","follow"})

    def test_clean_console_without_camera_modules_can_serve_status(self):
        with tempfile.TemporaryDirectory() as td:
            root=Path(td)
            for name in ("server","vision","roomba","control","recording","clean_button","lamp_sync","manual_arc","arc_detour","box_orbit","person_view","person_follow","box_follow","devices","output_worker"):
                shutil.copyfile(Path(__file__).with_name(name+".py"),root/(name+".py"))
            shutil.copytree(Path(__file__).with_name("web"),root/"web")
            script = """import json,os,sys,types
from pathlib import Path
from unittest.mock import Mock,patch
os.environ["LIGHTING_CAMERA"]=os.path.join(os.getcwd(),"missing")
sys.path.insert(0,os.getcwd())
sys.modules["lgpio"]=types.ModuleType("lgpio")
import server,devices,roomba
devices.RUNTIME=Path.cwd()
with patch.object(roomba.serial,"Serial",side_effect=roomba.serial.SerialException("offline fixture")),patch.object(devices,"pwm_channels",return_value=[]):
    robot=server.Control()
    try:
        h=server.Handler.__new__(server.Handler)
        h.server=types.SimpleNamespace(robot=robot)
        h.device=lambda:"viewer"
        h.send=Mock()
        h.path="/"; h.do_GET()
        assert h.send.call_args.args[0]==200 and b"pairScreen" in h.send.call_args.args[1]
        h.path="/api/state"; h.do_GET()
        assert h.send.call_args.args[0]==200
        s=json.loads(h.send.call_args.args[1])
        assert s["control"]=="free" and not s["camera_head"]["ready"] and s["camera_head"]["error"]
        assert s["lamp_sync"]["mode"]=="off" and "安装模型" in s["lamp_sync"]["error"]
        assert set(s["vision"]["unavailable"])=={"live","detect","follow"}
        robot.halt()
    finally: robot.close()
"""
            subprocess.run([sys.executable,"-I","-B","-c",script],cwd=root,check=True,timeout=10)


if __name__=="__main__": unittest.main()
