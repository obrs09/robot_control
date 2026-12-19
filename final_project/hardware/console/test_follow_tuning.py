"""Offline tests for capture, subject association, box ranging and wheel requests."""
import fcntl
import os
from pathlib import Path
import statistics
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

import test_controls as fixtures
import cv2
import numpy as np
import latest_frame
import person_preview as preview
from person_track import SubjectTrack
from box_follow import RangeFilter
from person_view import selected_person
import test_person_follow as follow
import vision
import recording


class CaptureTests(unittest.TestCase):
    def detect_once(self, boxes, locked=False, kind="person"):
        image = np.zeros((648,1152,3),np.uint8)
        detector = Mock(size=288,best_person_score=max(b["score"] for b in boxes))
        detector.detect.return_value = boxes
        with patch.object(preview,"latest",dict(frames=0,with_person=0)), \
             patch.object(preview,"pending_picture",None),patch.object(preview,"stop") as stop, \
             patch.object(preview,"person_thresholds",return_value=(30,30)), \
             patch.object(preview,"make_detector",return_value=(detector,None)), \
             patch.object(preview,"fetch_frame",return_value=(1,1.,image,"fixture")), \
             patch.dict(os.environ,LIGHTING_LOCK_PERSON="1" if locked else "0"):
            stop.is_set.side_effect = [False,True]
            preview.detect_loop(kind,tracking=True,boxes_only=True)
            self.assertEqual(preview.pending_picture[2],preview.latest["people" if kind=="person" else "faces"])
            return preview.latest

    def test_bed_is_removed_before_highest_selection_and_lock_acquisition(self):
        for locked in (False,True):
            with self.subTest(locked=locked):
                bg = dict(box=[643.629,5.572,1151.282,640.901],score=.76257)
                real = dict(box=[417,115,598,648],score=.61)
                result = self.detect_once([bg,real],locked)
                self.assertEqual(result["people"],[real])
                self.assertTrue(real["selected"])
                self.assertEqual(result["background_rejected"],1)
                self.assertEqual(result["best_person_score"],bg["score"])

    def test_even_a_high_score_background_cannot_start_a_track(self):
        bg = dict(box=[.496,.139,481.223,637.061],score=.90967)
        result = self.detect_once([bg],locked=True)
        self.assertEqual(result["people"],[])
        self.assertEqual(result["with_person"],0)
        self.assertEqual(result["track_state"],"searching")

    def test_seated_close_centered_and_side_cropped_people_are_retained(self):
        for box in ([382,152,762,645],[250,0,890,648],[0,0,210,648],[0,95,500,648]):
            with self.subTest(box=box):
                real = dict(box=box,score=.30)
                result = self.detect_once([real])
                self.assertEqual(result["people"],[real])
                self.assertTrue(real["selected"])

    def test_face_pipeline_does_not_use_body_geometry(self):
        face = dict(box=[0,0,630,645],score=.97)
        self.assertEqual(self.detect_once([face],kind="face")["faces"],[face])

    def test_close_exit_needs_a_recent_overlapping_narrow_person_and_cannot_chain(self):
        prior = dict(box=[224.689,1.77,533.88,634.925],score=.82051)
        edge = dict(box=[.496,.139,481.223,637.061],score=.90967)
        other = dict(box=[600,10,850,645],score=.94)
        def kept(age,p):
            return preview.filter_background([edge],(648,1152),2.,(2.-age,p))
        self.assertEqual(kept(.417,prior),[edge])
        for age,p in [(0.,prior),(.51,prior),(.2,edge),(.2,other),(.2,dict(prior,score=.4))]:
            self.assertEqual(kept(age,p),[])
        self.assertEqual(preview.filter_background([], (648,1152),2.,(1.9,prior)),[])

    def test_fragment_requires_a_larger_rejected_box_and_lower_score(self):
        large = dict(box=[643,2,1145,644],score=.617)
        small = dict(box=[944,4,1151,630],score=.303)
        other = dict(box=[0,3,190,640],score=.33)
        for scale in (1.,.5):
            def screen(*boxes):
                batch=[dict(p,box=[v*scale for v in p["box"]]) for p in boxes]
                return [p["score"] for p in preview.filter_background(batch,(648*scale,1152*scale))]
            self.assertEqual(screen(large,small,other),[.33])
            self.assertEqual(screen(small),[.303])
            self.assertEqual(screen(large,dict(small,score=.72)),[.72])

    def sizes_for(self, observations, *, threshold=45):
        """Replay detector output at the actual size requested on each frame."""
        image = np.zeros((648,1152,3),np.uint8)
        sizes = []
        detector = Mock(size=288,best_person_score=.9)
        def set_size(size):
            detector.size = size
            sizes.append(size)
        detector.set_size.side_effect = set_size
        def detect(image, **kwargs):
            obs = observations[len(sizes)-1]
            return obs(detector.size) if callable(obs) else obs
        detector.detect.side_effect = detect
        frames = [(i,i*.15,image,"fixture") for i in range(1,len(observations)+1)]
        with patch.object(preview,"latest",dict(frames=0,with_person=0)), \
             patch.object(preview,"pending_picture",None),patch.object(preview,"stop") as stop, \
             patch.object(preview,"person_thresholds",return_value=(30,threshold)), \
             patch.object(preview,"make_detector",return_value=(detector,None)), \
             patch.object(preview,"fetch_frame",side_effect=frames), \
             patch.dict(os.environ,LIGHTING_LOCK_PERSON="0"):
            stop.is_set.side_effect = [False]*len(frames)+[True]
            preview.detect_loop(tracking=True,boxes_only=True)
        return sizes

    def test_pi_edge_8697_to_7433_does_not_oscillate(self):
        def measured(size):
            margin,height,score = (8.697,.722,.90) if size==288 else (7.433,.714,.874)
            return [dict(box=[430,648-margin-height*648,600,648-margin],score=score)]
        self.assertEqual(self.sizes_for([measured]*32),[288]*3+[256]*29)

    def test_soft_edge_requires_consecutive_frames_before_fallback(self):
        good = [person(90,.9)]
        close = [person(4,.9)]
        moved = [person(165,.9)]
        self.assertEqual(self.sizes_for([good]*3+[close,good,close,close]+[good]*4+[moved]*4),
                         [288]*3+[256]*4+[288]*7+[256])

    def test_repeated_failed_resize_waits_for_clearer_framing(self):
        def edge(size):
            return [person(9 if size==288 else 4,.90)]
        good = [person(30,.9)]
        self.assertEqual(self.sizes_for([edge]*20+[good]*4),
                         [288]*3+[256]*2+[288]*18+[256])

    def test_scale_specific_failures_do_not_keep_retrying_the_same_subject(self):
        good = [person(90,.9)]
        moved = [person(170,.9)]
        for fail in ([], [person(90,.51)], [person(1,.9)], [person(90,.9),person(300,.8)]):
            with self.subTest(fail=fail):
                def at_size(size):
                    return good if size==288 else fail
                sizes = self.sizes_for([at_size]*80+[moved]*4)
                self.assertIn(256,sizes[:5])
                self.assertEqual(sizes[5:80],[288]*75)
                self.assertEqual(sizes[-4:],[288]*3+[256])

    def test_repeated_weak_score_or_small_height_return_to_search(self):
        good = [person(90,.90)]
        for weak in ([person(90,.51)], [dict(box=[100,40,170,200],score=.91)]):
            self.assertEqual(self.sizes_for([good]*3+[weak,weak,good]),[288]*3+[256]*2+[288])

    def test_severe_crop_missing_or_multiple_subjects_fall_back_immediately(self):
        good = [person(90,.9)]
        for unsafe in ([],[person(2,.9)], [person(100,.9),person(300,.8)], [person(100,.44)]):
            with self.subTest(unsafe=unsafe):
                self.assertEqual(self.sizes_for([good]*3+[unsafe,good]),[288]*3+[256,288])

    def test_score_and_height_jitter_do_not_toggle_or_override_user_cutoff(self):
        good = [person(90,.9)]
        marginal = [dict(box=[100,40,180,240],score=.58)]
        self.assertEqual(self.sizes_for([good]*3+[marginal]*8),[288]*3+[256]*8)
        self.assertEqual(self.sizes_for([good]*3+[marginal,good],threshold=65),[288]*3+[256,288])

    def test_raw_jpeg_is_encoded_once_per_requested_exposure(self):
        import preview as raw
        image = np.zeros((8,8,3),np.uint8)
        with patch.object(raw,"latest_image",(5,1.,image)),patch.object(raw,"jpeg",None), \
                patch.object(raw.cv2,"imencode",wraps=cv2.imencode) as encode:
            first = raw.encoded_frame()
            self.assertEqual(first[:2],(5,1.))
            self.assertIs(raw.encoded_frame(),first)
            encode.assert_called_once()
            raw.latest_image = 8,1.3,image
            self.assertEqual(raw.encoded_frame()[:2],(8,1.3))
            self.assertEqual(encode.call_count,2)

    def test_slot_skips_busy_reader_stale_and_duplicate_frames(self):
        with tempfile.TemporaryDirectory() as td:
            path = Path(td)/"image"
            writer = latest_frame.FrameWriter(path)
            image = np.arange(180,dtype=np.uint8).reshape(6,10,3)
            try:
                stamp = time.monotonic()
                self.assertTrue(writer.publish(1,stamp,image))
                self.assertEqual(path.stat().st_mode & 0o777,0o600)
                seq,when,copy = latest_frame.read_frame(path)
                np.testing.assert_array_equal(copy,image)
                self.assertIsNone(latest_frame.read_frame(path,(seq,when))[2])
                with path.open("rb") as reader:
                    fcntl.flock(reader,fcntl.LOCK_SH)
                    self.assertFalse(writer.publish(2,stamp,image))
                self.assertTrue(writer.publish(3,stamp,image+1))
                self.assertEqual(latest_frame.read_frame(path)[0],3)
                np.testing.assert_array_equal(copy,image)
                writer.publish(4,stamp-2,image)
                with self.assertRaises(ValueError):
                    latest_frame.read_frame(path)
                writer.publish(5,time.monotonic(),image[:2])
                self.assertEqual(latest_frame.read_frame(path)[2].shape,(2,10,3))
            finally:
                writer.close()
            self.assertFalse(path.exists())

    def test_shared_reader_falls_back_to_jpeg_when_slot_missing(self):
        with tempfile.TemporaryDirectory() as td,patch.object(preview,"urlopen") as http, \
                patch.dict(os.environ,LIGHTING_FRAME_PATH=str(Path(td)/"missing")):
            response = http.return_value.__enter__.return_value
            response.headers = {"X-Frame-Id":"5","X-Capture-Monotonic":"1.125"}
            response.read.return_value = cv2.imencode(".jpg",np.zeros((8,8,3),np.uint8))[1].tobytes()
            seq,stamp,image,mode = preview.fetch_frame(None)
            self.assertEqual((seq,stamp,image.shape,mode),(5,1.125,(8,8,3),"jpeg"))

    def test_resolution_returns_to_288_after_loss_and_only_last_preview_is_pending(self):
        image = np.zeros((300,400,3),np.uint8)
        detector = Mock(size=288,best_person_score=.9)
        detector.detect.side_effect = [[dict(box=[100,30,200,260],score=.9)] for _ in range(3)]+[[],[]]
        frames = [(i,float(i),image.copy(),"shared") for i in range(1,6)]
        with patch.object(preview,"latest",dict(frames=0,with_person=0)), \
              patch.object(preview,"pending_picture",None),patch.object(preview,"annotate") as draw, \
              patch.object(preview,"make_detector",return_value=(detector,None)), \
              patch.object(preview,"fetch_frame",side_effect=frames),patch.object(preview,"stop") as stop:
            stop.is_set.side_effect = [False]*5+[True]
            preview.detect_loop(tracking=True,boxes_only=True)
            self.assertEqual([c.args[0] for c in detector.set_size.call_args_list],[288,288,288,256,288])
            self.assertEqual(preview.latest["frames"],5)
            self.assertEqual(preview.pending_picture[0],5)
            draw.assert_not_called()
            with patch.object(preview,"picture",None):
                stop.is_set.side_effect = [False,True]
                preview.preview_loop()
                draw.assert_called_once()
                self.assertEqual(preview.picture[0],5)

    @unittest.skipUnless((fixtures.source_camera / "results/20261120/person-live.jpg").is_file(),
                         "Optional local camera photo is not distributed")
    def test_real_photo_returns_to_original_scale_after_switching_input(self):
        photo = fixtures.source_camera/"results/20261120/person-live.jpg"
        image = cv2.imread(str(photo))
        detector,_ = preview.make_detector("person",True,True)
        original = detector.detect(image)[0]["box"]
        detector.set_size(256)
        self.assertGreater(preview.SubjectTrack().select(detector.detect(image),45,1.)["score"],.45)
        np.testing.assert_allclose(detector.detect(image)[0]["box"],original,atol=55)
        detector.set_size(288)
        np.testing.assert_allclose(detector.detect(image)[0]["box"],original,atol=.01)


def person(x,score):
    return dict(score=score,box=[x,30,x+100,330])


class SelectionTests(unittest.TestCase):
    def test_score_swap_keeps_original_only_when_requested(self):
        tracker = SubjectTrack()
        a,b = person(50,.95),person(400,.7)
        self.assertIs(tracker.select([a,b],45,1.),a)
        a,b = person(63,.58),person(380,.98)
        a["selected"] = True
        self.assertIs(tracker.select([b,a],45,1.2),a)
        obs = dict(people=[b,a],selection="locked",track_state=tracker.state,track_id=tracker.id)
        self.assertIs(selected_person(obs),a)
        self.assertIs(selected_person(dict(obs,selection="highest")),b)
        self.assertIsNone(selected_person(dict(obs,person_percent=60)))
        b["selected"] = True
        self.assertIsNone(selected_person(obs))

    def test_missing_never_issues_a_prediction_or_switches_to_a_bystander(self):
        t = SubjectTrack()
        t.select([person(50,.8)],45,1.)
        self.assertIsNone(t.select([person(400,.99)],45,1.2))
        self.assertEqual(t.state,"missing")
        self.assertIsNotNone(t.select([person(57,.66)],45,1.4))
        self.assertIsNone(t.select([person(62,.86)],45,3.))
        self.assertEqual(t.state,"lost")
        self.assertIsNone(t.select([person(62,.99)],45,3.2))

    def test_crossing_requires_explicit_reselection(self):
        initial = SubjectTrack()
        self.assertIsNone(initial.select([person(70,.7),person(80,.9)],45,.9))
        self.assertEqual(initial.state,"ambiguous")
        t = SubjectTrack()
        t.select([person(80,.8)],45,1.)
        self.assertIsNone(t.select([person(75,.94),person(85,.8)],45,1.2))
        self.assertEqual(t.state,"ambiguous")
        self.assertIsNone(t.select([person(82,.88)],45,1.4))

    def test_detector_restart_cannot_adopt_a_new_id_or_fallback_to_highest(self):
        with patch("vision.threading.Thread.start"):
            v = vision.Vision()
        v.change("follow","person")
        v.select_person("locked")
        def cycle(identity,policy="locked"):
            def service(name,wanted):
                if name!="person_preview" or not wanted:
                    return {},""
                return dict(fresh=True,capture=time.monotonic(),sequence=1,frames=1,selection=policy,
                            track_id=identity,track_state="tracking",
                            people=[person(360,.98),dict(person(45,.74),selected=True)]),""
            v.quit.clear()
            with patch.object(v,"service",side_effect=service),patch.object(v.quit,"wait",side_effect=lambda _:v.quit.set()):
                v.run()
        cycle("first")
        self.assertEqual(v.state(recording=True)["score"],.74)
        cycle("replacement")
        self.assertFalse(v.observation())
        cycle(None,"highest")
        self.assertFalse(v.observation())
        v.select_person("locked")
        cycle("replacement")
        self.assertTrue(v.observation())


class RangeTests(unittest.TestCase):
    def setUp(self):
        self.scene = follow.BoxRangeTests()
        self.f = self.scene.locked()

    def test_axle_travel_does_not_become_subject_speed(self):
        r = RangeFilter()
        for i in range(12):
            r.update(1+i*.2,3.-.02*i,(.02*i,0.),(3.,0.),1.)
        self.assertAlmostEqual(r.velocity,0.)
        self.assertAlmostEqual(r.rate,-.1)
        self.assertAlmostEqual(r.value,2.78)

    def test_jitter_spikes_and_repeated_polls_do_not_initiate_motion(self):
        f = self.f
        filtered,raw = [],[]
        for i,d in enumerate([2.,2.02,1.98,2.28,2.,1.98,2.03,2.,2.01]):
            t = 1.4+i*.2
            self.scene.sample(f,t,3+i,d)
            self.assertEqual(f.motion()[0],(0,0))
            raw.append(f.estimate)
            filtered.append(f.filtered())
            self.scene.sample(f,t,3+i,d)
            self.assertEqual(f.filtered(),filtered[-1])
        self.assertLess(statistics.pstdev(filtered),statistics.pstdev(raw)*.5)

    def test_receding_target_starts_early_but_near_measurement_brakes_immediately(self):
        f = self.f
        for i,d in enumerate((2.04,2.09,2.15)):
            self.scene.sample(f,1.4+i*.2,3+i,d)
        self.assertGreater(f.ranging.rate,0.)
        self.assertLess(f.estimate-f.goal,.18)
        self.assertGreater(min(f.drive_motion(1.8)),0)
        self.scene.sample(f,2.,6,2.05)
        self.assertEqual(f.drive_motion(2.),(0,0))
        self.assertIsNone(f.ramp)

    def test_posture_change_blocks_drive_and_serious_occlusion_clears_reference(self):
        f = self.f
        f.set_goal(1.5)
        self.scene.sample(f,1.4,3,obs=follow.box_frame(2.,1.4,3,aspect=.46))
        self.assertEqual(f.state()["range_quality"],"reduced")
        self.assertEqual(f.motion()[0],(0,0))
        self.scene.sample(f,1.6,4,obs=follow.box_frame(2.,1.6,4,aspect=.52))
        self.assertIsNone(f.lock_id)
        self.assertIsNone(f.ranging.raw)

    def test_wheel_ramp_and_loss_do_not_coast_or_retain_velocity(self):
        f = self.f
        f.set_goal(1.5)
        speeds = [f.drive_motion(1.2+i*.04)[0] for i in range(10)]
        self.assertTrue(0<speeds[0]<75)
        self.assertEqual(speeds[-1],75)
        self.assertTrue(all(0<=b-a<=11 for a,b in zip(speeds,speeds[1:])))
        self.scene.sample(f,1.6,3,obs=dict(follow.box_frame(2.,1.6,3),people=[]))
        self.assertEqual(f.drive_motion(1.6),(0,0))
        self.assertIsNone(f.ranging.rate)
        self.assertIsNone(f.ramp)

    def test_telemetry_does_not_replace_raw_range_with_a_prediction(self):
        self.scene.sample(self.f,1.4,3,2.08)
        state = self.f.state()
        row = recording.telemetry(dict(follow=state))
        self.assertEqual(row["follow_raw_m"],2.08)
        self.assertEqual(row["follow_estimated_m"],state["estimated_m"])
        self.assertEqual(row["follow_range_quality"],"normal")
        self.assertGreater(row["follow_range_rate_m_s"],0.)

    def test_prediction_cannot_extend_an_old_exposure(self):
        self.f.set_goal(1.5)
        self.assertGreater(min(self.f.drive_motion(1.2)),0)
        self.assertEqual(self.f.drive_motion(2.06),(0,0))
        self.assertIsNone(self.f.ramp)

    def test_severe_ambiguity_retires_reference_even_with_high_scoring_bystander(self):
        obs = dict(follow.box_frame(2.,1.4,3),selection="locked",track_state="ambiguous",track_id="x")
        self.scene.sample(self.f,1.4,3,obs=obs)
        self.assertIsNone(self.f.lock_id)
        self.assertIsNone(self.f.scale)
        self.assertIn("重新选人",self.f.problem)
        self.assertEqual(self.f.drive_motion(1.4),(0,0))

    def test_ramp_preserves_no_reverse_and_speed_cap_through_turns(self):
        f = self.f
        f.set_goal(1.5)
        for cap in (25,75,150):
            f.release()
            f.speed = cap
            for i,bearing in enumerate((0.,.3,.41,.45,.1,-.4,-.5,-.21,0.,0.)):
                f.bearing = bearing
                wheels = f.drive_motion(1.2+i*.06)
                self.assertLessEqual(max(map(abs,wheels)),cap)
                self.assertGreaterEqual(sum(wheels),0)
                if abs(bearing)>.39:
                    self.assertEqual(sum(wheels),0)
