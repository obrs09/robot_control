"""2.20 m live trial regressions. No camera, motors, radio or network required."""
import unittest
from unittest.mock import patch, Mock

import test_controls as fixtures
import test_manual_arc as motions
import person_preview as preview
import numpy as np
import vision
import recording


# Independent exposures, outputs/arc_220_20261218/arc_all.csv. Source image 1152x648.
BOXES = {
    14646: ([327.859,174.605,456.163,512.798], .692337),
    14649: ([327.259,174.065,457.541,514.198], .674119),
    14651: ([435.718,175.212,559.334,505.012], .776275),
    14654: ([389.977,176.541,497.237,351.297], .448961),
    14656: ([345.247,170.284,469.151,512.481], .590806),
    14659: ([311.745,170.886,434.890,348.340], .505712),
    14661: ([296.604,172.100,443.149,517.019], .751996),
}


def detection(seq):
    box, score = BOXES[seq]
    return dict(box=list(box), score=score)


class ArcCameraTests(unittest.TestCase):
    def test_orbit_search_and_original_image_errors(self):
        full=np.zeros((648,1152,3),np.uint8)
        crop,origin=preview.orbit_view(full,0)
        self.assertEqual(crop.shape,(450,800,3))
        item=dict(box=[257,145,349,331],score=.6)
        self.assertEqual(preview.restore_orbit_boxes([item],origin)[0]["box"],[433,235,525,421])
        wide,origin=preview.orbit_view(full,1)
        self.assertIs(wide,full)
        self.assertEqual(preview.restore_orbit_boxes([item],origin),[item])

    @unittest.skipUnless((fixtures.source_camera / "results/20261120/person-live.jpg").is_file(),
                         "Optional local camera photo is not distributed")
    def test_surveyed_orbit_preserves_width_and_drops_only_padding(self):
        import cv2
        model,pose=preview.make_detector("person",True,True,orbit=True)
        self.assertEqual((model.size,model.input_height),(288,192))
        self.assertIsNone(pose)
        img=cv2.imread(str(fixtures.source_camera/"results/20261120/person-live.jpg"))
        img=cv2.resize(img,(1152,648))
        square,_=preview.make_detector("person",True,True)
        np.testing.assert_allclose(model.detect(img)[0]["box"],square.detect(img)[0]["box"],atol=45)
        with self.assertRaises(ValueError):
            preview.make_detector("person",True,True,arc=True,orbit=True)
        with patch("vision.threading.Thread.start"):
            v=vision.Vision()
        v.change("follow","person")
        v.set_box_follow(True,orbit=True)
        self.assertTrue(v.orbit_follow)
        v.set_box_follow(True,arc=True)
        self.assertFalse(v.orbit_follow)

    def test_small_seated_target_stays_central_even_with_three_full_view_hits(self):
        # Real full-frame results from frames 3435, 3441, 3444, then 3473.
        seated = [
            dict(box=[486.183,292.231,638.003,463.742],score=.377459),
            dict(box=[485.677,292.503,653.495,519.837],score=.389729),
            dict(box=[487.025,293.448,607.020,444.450],score=.367094),
            dict(box=[484.096,269.755,650.993,492.782],score=.612468),
        ]
        image=np.zeros((648,1152,3),np.uint8)
        framing=preview.ArcFraming()
        for person in seated[:3]:
            self.assertFalse(framing.select(image,[person],30))
        self.assertEqual(framing.region,(224,107,704,433))
        self.assertTrue(framing.select(image,[seated[-1]],30))
        self.assertEqual(framing.region,(224,107,704,433))
        for people in ([detection(14646)], [seated[0],seated[1]],
                       [dict(box=[155,230,285,450],score=.73)]):
            framing=preview.ArcFraming()
            for frame in (people,people,people):
                self.assertFalse(framing.select(image,frame,30))
            self.assertEqual(framing.region,())

    def test_seated_shortening_is_checked_before_lock_can_be_used(self):
        # Consecutive frames 3467, 3470, 3473, 3476. The last lost 27% of its height.
        guard=preview.ArcBoxCheck()
        detector=Mock()
        detector.detect.return_value=[]
        image=np.zeros((648,1152,3),np.uint8)
        for seq,height in enumerate([222.013,223.709,223.027,163.02]):
            person=dict(box=[485,271,638,271+height],score=.416985)
            result,status=guard.check(detector,image,[person],seq*.2,.3)
        detector.detect.assert_called_once()
        self.assertEqual((result,status),([],"unconfirmed"))

    def test_centre_view_picked_once_before_lock_maps_to_original_pixels(self):
        img=np.zeros((648,1152,3),np.uint8)
        framing=preview.ArcFraming()
        full=[detection(14646)]
        for hits in ([],full,[]):
            self.assertIs(framing.prepare(img),img)
            self.assertFalse(framing.select(img,hits,30))
        for hits in ([],full,full,full,[],[]):
            self.assertTrue(framing.select(img,hits,30))
            self.assertEqual(framing.prepare(img).shape,(433,704,3))
        self.assertEqual(framing.original([dict(box=[232,100,384,370],score=.72)]),
                         [dict(box=[456,207,608,477],score=.72)])

    def test_same_footprint_through_three_good_exposures_and_short_box(self):
        # The former 288 -> 256 change was triggered after the first three frames.
        det = Mock(size=416, input_height=256, best_person_score=.8)
        det.recheck.detect.return_value=[]
        images = np.zeros((648,1152,3),np.uint8)
        stream = iter(BOXES)
        def read(*_):
            seq = next(stream)
            det.detect.return_value = [detection(seq)]
            return seq,seq/15,images,"test"
        with patch.object(preview,"latest",dict(frames=0,with_person=0)), \
             patch.object(preview,"pending_picture",None),patch.object(preview,"stop") as stop, \
             patch.object(preview,"person_thresholds",return_value=(30,30)), \
             patch.object(preview,"make_detector",return_value=(det,None)), \
             patch.object(preview,"fetch_frame",side_effect=read):
            stop.is_set.side_effect=[False]*len(BOXES)+[True]
            preview.detect_loop("person",tracking=True,boxes_only=True,arc=True)
            det.set_size.assert_not_called()
            self.assertEqual(preview.latest["detector_height"],256)
            self.assertEqual(preview.latest["detector_size"],416)
            self.assertEqual(preview.latest["sequence"],14661)

    @unittest.skipUnless((fixtures.source_camera / "results/20261120/person-live.jpg").is_file(),
                         "Optional local camera photo is not distributed")
    def test_arc_removes_padding_keeps_full_frame_and_coordinates(self):
        import cv2
        image=cv2.imread(str(fixtures.source_camera/"results/20261120/person-live.jpg"))
        regular,_=preview.make_detector("person",False,True)
        arc,pose=preview.make_detector("person",True,True,arc=True)
        self.assertIsNone(pose)
        self.assertEqual((arc.size,arc.input_height),(416,256))
        self.assertEqual((arc.recheck.size,arc.recheck.input_height),(256,192))
        self.assertEqual(len(arc.recheck.grids),1008)
        self.assertEqual(len(arc.grids),2184)
        self.assertEqual(len(regular.grids),3549)
        self.assertEqual((arc.grids[52*32].tolist(),arc.grids[-1].tolist()),([0,0],[12,7]))
        # A landscape capture must keep the exact 416-wide sampling scale.
        image=cv2.resize(image,(1152,648))
        orig=regular.detect(image)[0]["box"]
        box=arc.detect(image)[0]["box"]
        np.testing.assert_allclose(box,orig,atol=45)
        self.assertEqual(regular.input_height,416)

    def test_mode_switch_discards_prior_profile_and_restarts_only_for_new_mode(self):
        with patch("vision.threading.Thread.start"):
            v=vision.Vision()
        v.change("follow","person")
        v.set_box_follow(True)
        v.model=dict(fresh=True,sequence=1)
        g=v.generation
        v.set_box_follow(True,arc=True)
        self.assertGreater(v.generation,g)
        self.assertNotIn("sequence",v.observation())
        new=v.generation
        v.set_box_follow(True,arc=True)
        self.assertEqual(v.generation,new)
        with patch.object(vision,"camera_json",side_effect=OSError),patch("vision.subprocess.Popen") as launch, \
             patch.object(v.quit,"wait",side_effect=lambda _:v.quit.set()),patch.object(v,"stop_child"):
            v.run()
        self.assertIn("--arc", launch.call_args.args[0])
        v.set_box_follow(True)
        self.assertFalse(v.arc_follow)
        self.assertGreater(v.generation,new)

    def test_lock_must_not_use_short_last_frame_as_reference(self):
        a=motions.ManualArc()
        for i,seq in enumerate((14649,14651,14654)):
            stamp=1+i*.2
            obs,cam=motions.project(motions.START,motions.PERSON,stamp,i)
            box=obs["people"][0]["box"]
            h=BOXES[seq][0][3]-BOXES[seq][0][1]
            box[1:4:2]=[100,100+h]
            base=motions.base_sample(motions.START,stamp)
            a.update(base,cam,obs,motions.LAYOUT,0.,stamp,0.)
        with self.assertRaisesRegex(ValueError,"尺寸|高度"):
            a.lock(3.,4,base,stamp)
        self.assertIsNone(a.center)

    def test_weak_short_exposure_never_reuses_or_fabricates_target(self):
        arc=motions.locked_arc()
        obs,cam=motions.project(motions.START,motions.PERSON,1.4,6)
        obs["arc_box_check"]="unconfirmed"
        arc.update(motions.base_sample(motions.START,1.4),cam,obs,motions.LAYOUT,0.,1.4,0.)
        self.assertIn("缩小",arc.problem)
        self.assertFalse(arc.state()["ready"])
        self.assertIsNone(arc.aim)
        self.assertEqual(arc.lock_id,10)
        self.assertEqual(recording.telemetry({"vision":obs})["arc_box_check"],"unconfirmed")

    def test_same_exposure_retry_requires_matching_head_width_and_height(self):
        image=np.zeros((648,1152,3),np.uint8)
        # Centre x=443.607 on a 864-wide strip starting at x=12.
        image[0,12]=73
        def verify(second):
            guard=preview.ArcBoxCheck()
            detector=Mock()
            detector.detect.return_value=second
            for seq in (14646,14649,14651,14654):
                result,status=guard.check(detector,image,[detection(seq)],seq/15,.3)
            self.assertEqual(detector.detect.call_count,1)
            mirror=detector.detect.call_args.args[0]
            self.assertEqual(mirror.shape,(648,864,3))
            self.assertEqual(mirror[0,-1,0],73)
            return result,status
        # Alternate pass boxes are synthetic. Coordinates must map back to this exposure.
        good=dict(box=[377,176,487,511],score=.82)
        out,flag=verify([good])
        self.assertEqual(flag,"verified")
        self.assertEqual(out[0]["box"],[389,176,499,511])
        self.assertEqual(out[0]["score"],BOXES[14654][1])
        for wrong in ([],[good,good],[dict(good,score=.31)],
                      [dict(good,box=[100,176,210,511])],[dict(good,box=[379,176,487,353])],
                      [dict(good,box=[379,176,864,511])]):
            out,flag=verify(wrong)
            self.assertEqual(flag,"unconfirmed")
            self.assertEqual(out,[])

    def test_verified_orientation_runs_first_next_time_and_returns_camera_coordinates(self):
        guard=preview.ArcBoxCheck()
        img=np.zeros((648,1152,3),np.uint8)
        img[0,0]=21
        full=dict(box=[485,271,638,494],score=.61)
        short=dict(box=[485,271,638,434],score=.42)
        mirror=dict(box=[514,271,667,494],score=.74)
        detector=Mock()
        detector.detect.return_value=[dict(box=[356,271,509,494],score=.74)]
        for seq,person in enumerate((full,full,short)):
            view=guard.prepare(img)
            self.assertEqual(view[0,0,0],21)
            people,status=guard.check(detector,view,[person],seq*.2,.3)
        self.assertEqual(status,"verified")
        self.assertEqual(guard.original(people,1152)[0]["box"],full["box"])
        view=guard.prepare(img)
        self.assertEqual(view[0,-1,0],21)
        people,status=guard.check(detector,view,[mirror],.6,.3)
        self.assertEqual(status,"normal")
        self.assertEqual(guard.original(people,1152)[0]["box"],full["box"])
        detector.detect.assert_called_once()
        self.assertEqual(guard.check(detector,guard.prepare(img),[],.8,.3),([],"missing"))
        self.assertEqual(guard.prepare(img)[0,0,0],21)

    def test_arc_rejects_stale_observation_even_after_recheck(self):
        a=motions.locked_arc()
        obs,cam=motions.project(motions.START,motions.PERSON,1.4,6)
        obs["arc_box_check"]="verified"
        obs["capture"]=1.4-.86
        a.update(motions.base_sample(motions.START,1.4),cam,obs,motions.LAYOUT,0.,1.4,0.)
        self.assertIn("过期",a.problem)
        self.assertFalse(a.state()["ready"])
