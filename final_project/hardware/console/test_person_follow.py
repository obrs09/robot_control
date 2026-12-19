"""Flat-floor scenes, rendered landmarks and console HTTP/OI tests. No physical devices."""
import csv
import json
import math
import time
import unittest
from copy import deepcopy
from dataclasses import replace
from pathlib import Path
from unittest.mock import Mock

import test_controls as fixtures
from camera_to_head import HEAD_X_MM, HEAD_Y_MM, transforms
from lamp_sync import Alignment
from person_follow import PersonFollow
from box_follow import BoxFollow
from person_view import rotate
from roomba import WHEEL_SPAN_MM
from test_manual_arc import LAYOUT, LIMITS, START, base_sample


def frame(pose, target, now, seq, pan=None, pitch=-10., shoulder_z=.84, ankle_z=-.49):
    x, y, yaw = pose
    bx, by = rotate(target[0]-x, target[1]-y, -yaw)
    if pan is None:
        pan = max(-80., min(80., math.degrees(math.atan2(by, bx))))
    matrix = transforms(camera_pan=pan, camera_tilt=-pitch)["C_from_H"]
    points = []
    for height in (shoulder_z, ankle_z):
        body = (bx*1000-HEAD_X_MM, by*1000-HEAD_Y_MM, height*1000, 1.)
        u, v, z = (sum(a*b for a,b in zip(row,body)) for row in matrix[:3])
        focal = 8.3*180/math.pi
        points.append([576+focal*u/z, 324+focal*v/z])
    shoulder, foot = points
    box = [min(shoulder[0],foot[0])-30, max(0,shoulder[1]-24),
           max(shoulder[0],foot[0])+30, min(648,foot[1]+10)]
    person = dict(box=box, score=.94, follow_points=points)
    obs = dict(fresh=True, capture=now, sequence=seq, width=1152, height=648, target="person", people=[person])
    return obs, (now, dict(ready=True, enabled=[True,True], position=[pan,pitch]))


def see(follower, target, now, seq, pose=START, **angles):
    obs, cam = frame(pose, target, now, seq, **angles)
    base = base_sample(pose, now)
    follower.update(base, cam, obs, LAYOUT, 0., now, 0.)
    return base


def calibrated(distance=3., goal=3.):
    follower = PersonFollow()
    for i in range(3):
        base = see(follower, (distance,0.), 1.+.1*i, i)
    follower.lock(distance, goal, 9, base, 1.2)
    return follower


def walking_course():
    follower = calibrated()
    follower.speed = 145
    x, y, yaw = START
    errors, history = [], []
    for i in range(460):
        t, now = i*.1, 1.3+i*.1
        target = (3.+.09*min(t,14.), .09*max(0.,min(t-14.,16.)))
        obs, cam = frame((x,y,yaw), target, now, i+3)
        history.append(obs)
        # New recognition at 5 Hz, returned one exposure period late.
        idx = max(0,(i//2)*2-2)
        follower.update(base_sample((x,y,yaw),now), cam, history[idx], LAYOUT, 0., now, 0.)
        if follower.problem: raise AssertionError(follower.problem)
        (left, right), _ = follower.motion()
        assert left+right >= 0 and max(abs(left),abs(right)) <= follower.speed
        follower.closing = (left,right) != (0,0)
        delta = (right-left)/WHEEL_SPAN_MM*.1
        travel = (right+left)/2000*.1
        x += travel*math.cos(yaw+delta/2)
        y += travel*math.sin(yaw+delta/2)
        yaw += delta
        errors.append(math.hypot(x-target[0],y-target[1])-3.)
    return x, y, yaw, errors, (left,right)


class RangeTests(unittest.TestCase):
    def test_phone_geometry_at_ankle_horizon_calibrates_without_moving(self):
        # Reconstruct the displayed centre error and commanded gimbal pose.
        # The screenshot did not include landmarks, so vary ankle y across level.
        horizon=324+8.3*180/math.pi*math.tan(math.radians(15.8))
        for dy in (-6.,0.,6.,12.):
            with self.subTest(dy=dy):
                f=PersonFollow()
                for i in range(5):
                    t=1.+.25*i
                    base=base_sample(START,t)
                    foot=horizon+dy+(0,1,-1,0,1)[i]
                    chosen=dict(score=.82,box=[504,135,705,504],
                                follow_points=[[604.4,669.-foot],[604.4,foot]])
                    obs=dict(fresh=True,capture=t,sequence=i,width=1152,height=648,
                             people=[dict(score=.61,box=[80,30,240,480]),chosen])
                    cam=(t,dict(ready=True,enabled=[True,True],position=[-9.,-15.8]))
                    f.update(base,cam,obs,LAYOUT,0.,t,0.)
                    if i==0: f.request_calibration(2.,2.,7,base,t)
                self.assertEqual(f.lock_id,7,f.problem or f.note)
                self.assertTrue(f.state()["ready"])
                self.assertAlmostEqual(f.estimate,2.,delta=.03)
                self.assertIsNone(f.run_id)

    def test_nearly_level_ankles_follow_moving_subject_and_reject_bad_geometry(self):
        f=PersonFollow()
        for i in range(3):
            base=see(f,(2.,0.),1.+i*.15,i,pitch=-15.8,ankle_z=-.31)
        f.lock(2.,2.,10,base,1.3)
        for i in range(1,7):
            d=2.+.1*i
            see(f,(d,0.),1.3+i*.2,i+3,pitch=-15.8+i*.6,ankle_z=-.31)
            self.assertAlmostEqual(f.estimate,d,delta=.01)
        sight=f.sights[-1]
        for bad in (replace(sight,foot=(*sight.foot[:2],.09)),
                    replace(sight,foot=sight.ray),replace(sight,foot=(.98,.2,0.))):
            with self.assertRaises(ValueError): f.locate(bad)

    def test_span_is_the_distance_source_and_level_shoulder_never_divides_by_zero(self):
        f=calibrated()
        sight=f.sights[-1]
        f.point=None
        # Shoulder-only ranging would return 3 m even after this perturbation.
        lower=sight.foot[2]*1.1
        f.locate(replace(sight,foot=(*sight.foot[:2],lower)))
        span=(f.heights[1]-f.heights[0])/(sight.ray[2]-lower)
        self.assertAlmostEqual(math.dist(sight.origin[:2],f.point),span)
        self.assertLess(f.estimate,2.99)
        f.heights=sight.origin[2]-1.2,sight.origin[2]
        f.point=None
        f.locate(replace(sight,ray=(*sight.ray[:2],0.),foot=(*sight.ray[:2],-.4)))
        self.assertAlmostEqual(math.dist(sight.origin[:2],f.point),3.)

    def test_real_motion_does_not_get_frozen_by_ankle_jitter_filter(self):
        f=calibrated(2.,2.)
        for i in range(1,7):
            see(f,(2.+i*.025,0.),1.2+.2*i,i+3)
            self.assertAlmostEqual(f.estimate,2.+i*.025,delta=.003)

    def test_first_offline_click_can_land_on_the_last_online_exposure(self):
        f=PersonFollow()
        see(f,(3.,0.),1.,1)
        offline=dict(online=False,zero_pending=False,direction=None)
        obs,cam=frame(START,(3.,0.),1.,1)
        f.update(offline,cam,obs,LAYOUT,0.,1.01,0.)
        f.request_calibration(3.,2.,7,offline,1.01)
        f.update(offline,cam,obs,LAYOUT,0.,1.02,0.)
        self.assertTrue(f.state()["calibrating"])
        self.assertFalse(f.sights)
        for i in (2,3,4):
            t=1.+i*.2
            obs,cam=frame(START,(3.,0.),t,i)
            f.update(offline,cam,obs,LAYOUT,0.,t,0.)
        self.assertTrue(f.state()["preview_only"])
        self.assertIsNone(f.lock_id)

    def test_top_score_and_intermittent_landmarks_no_longer_stuck_at_one(self):
        f = PersonFollow()
        for i in range(5):
            now = 1. + i*.27
            obs, cam = frame(START, (3.,0.), now, i)
            top = obs["people"][0]
            if i%2:
                del top["follow_points"]
            obs["people"].insert(0, dict(box=[80,80,240,530],score=.73))
            base = base_sample(START, now)
            for _ in range(4):
                f.update(base,cam,obs,LAYOUT,0.,now,0.)
            self.assertEqual(len(f.sights), i//2+1, f.problem)
        f.lock(3.,2.,12,base,now)
        self.assertAlmostEqual(f.estimate,3.)
        obs,cam=frame(START,(3.,0.),2.4,6)
        other,_=frame(START,(3.,1.),2.4,6,pan=0.)
        obs["people"].append(dict(other["people"][0],score=.98))
        f.update(base_sample(START,2.4),cam,obs,LAYOUT,0.,2.4,0.)
        self.assertIsNone(f.lock_id)
        self.assertIsNone(f.aim)

    def test_offline_preview_never_becomes_a_drive_lock(self):
        f=PersonFollow()
        offline=dict(online=False,zero_pending=False,direction=None)
        for i in range(3):
            now=1.+i*.25
            obs,cam=frame(START,(3.,0.),now,i)
            f.update(offline,cam,obs,LAYOUT,0.,now,0.)
            if i==0:
                f.request_calibration(3.,2.,10,offline,now)
        self.assertTrue(f.state()["preview_only"])
        self.assertAlmostEqual(f.state()["estimated_m"],3.)
        self.assertIsNone(f.lock_id)
        self.assertIsNone(f.aim)
        self.assertEqual(f.motion()[0],(0,0))
        for i in range(4):
            see(f,(3.,0.),2.+i*.1,i+3)
        self.assertIsNone(f.lock_id)
        self.assertIsNone(f.estimate)
        self.assertFalse(f.state()["calibrating"])

    def test_calibration_timeout_cancel_and_disconnect_never_arm_a_lock(self):
        for mode in ("timeout","cancel","offline","epoch"):
            with self.subTest(mode=mode):
                f=PersonFollow()
                base=see(f,(3.,0.),1.,1)
                f.request_calibration(3.,2.,7,base,1.)
                self.assertTrue(f.state()["calibrating"])
                if mode=="cancel": f.release()
                for i in range(4):
                    t=(21. if mode=="timeout" else 1.2)+i*.1
                    obs,cam=frame(START,(3.,0.),t,i+2)
                    b=base_sample(START,t)
                    if mode=="offline": b["online"]=False
                    if mode=="epoch": b["odom_epoch"]=8
                    f.update(b,cam,obs,LAYOUT,0.,t,0.)
                self.assertFalse(f.state()["calibrating"])
                self.assertIsNone(f.lock_id)

    def test_experiment_h_calibrates_at_real_capture_and_processing_times(self):
        root=Path(__file__).resolve().parents[2]/"outputs/experiment_H_20261204/raw"
        if not root.is_dir():
            self.skipTest("optional experiment H recordings are absent")
        for station in ("test165","ref200","test235"):
            with self.subTest(station=station):
                data=json.loads((root/(station+".json")).read_text(encoding="utf-8-sig"))
                rows=data["rows"]
                follower=PersonFollow()
                requested=PersonFollow()
                cam=dict(position=data["initial"][0],ready=True,enabled=[True,True])
                start=rows[0]["stamp"]-.5
                accepted=0
                i=-1
                for j in range(int((rows[-1]["stamp"]+rows[-1]["age"]+.3-start)/.025)):
                    now=start+j*.025
                    previous=i
                    while i+1<len(rows) and rows[i+1]["stamp"]+rows[i+1]["age"]<=now:
                        i+=1
                    obs={} if i<0 else dict(width=1152,height=648,capture=rows[i]["stamp"],
                                            sequence=rows[i]["seq"],people=rows[i]["people"],fresh=True)
                    base=base_sample(START,now)
                    follower.update(base,(now,cam),obs,dict(tracking_calibration=data["layout"]),data["tray"],now,0.)
                    requested.update(base,(now,cam),obs,dict(tracking_calibration=data["layout"]),data["tray"],now,0.)
                    if previous==-1 and i==0:
                        requested.request_calibration(int(station[-3:])/100.,2.,88,base,now)
                    if requested.problem:
                        self.assertFalse(requested.state()["ready"])
                        self.assertIsNone(requested.aim)
                    self.assertIsNone(requested.run_id)
                    if i!=previous and follower.state()["ready"]:
                        sample=deepcopy(follower)
                        try:
                            sample.lock(int(station[-3:])/100.,3.,77,base,now)
                        except ValueError:
                            continue
                        self.assertIsNone(sample.run_id)
                        accepted+=1
                self.assertGreaterEqual(accepted,10)
                self.assertEqual(requested.lock_id,88,requested.note)

    def test_pi_cadence_repeated_poll_preserves_three_distinct_samples(self):
        f=PersonFollow()
        # 750 ms from exposure to result, one result every 500 ms. Simulate
        # the regular pose history as well as 40 Hz repeated detector reads.
        for i in range(80):
            t=10+i*.025
            base=base_sample(START,t)
            _,cam=frame(START,(3.,0.),t,0)
            f.update(base,cam,{},LAYOUT,0.,t,0.)
        for seq in range(3):
            capture=11.25+seq*.5
            obs,cam=frame(START,(3.,0.),capture,seq)
            for i in range(20 if seq<2 else 8):
                t=capture+.75+i*.025
                base=base_sample(START,t)
                f.update(base,(t,cam[1]),obs,LAYOUT,0.,t,0.)
                self.assertEqual(len(f.sights),seq+1,f.problem)
        self.assertTrue(f.state()["ready"])
        self.assertTrue(f.state()["waiting_frame"])
        f.lock(3.,2.5,9,base,t)
        self.assertIsNone(f.aim)
        self.assertIsNone(f.run_id)
        t=capture+1.45
        f.update(base_sample(START,t),(t,cam[1]),obs,LAYOUT,0.,t,0.)
        self.assertIsNone(f.lock_id)
        self.assertFalse(f.sights)

    def test_stale_new_result_does_not_get_the_cached_frame_exception(self):
        f=calibrated()
        obs,cam=frame(START,(3.,0.),1.3,8)
        f.update(base_sample(START,2.2),(2.2,cam[1]),obs,LAYOUT,0.,2.2,0.)
        self.assertIn("过期",f.problem)
        self.assertIsNone(f.lock_id)

    def test_ankle_noise_does_not_steer_or_shorten_shoulder_range(self):
        f = calibrated()
        sight = f.sights[-1]
        x, y, z = sight.foot
        # A small lateral shift and an ankle projected about 10% nearer.
        angle = math.atan2(y, x) + .035
        f.locate(replace(sight, foot=(math.cos(angle), math.sin(angle), z*1.1)))
        self.assertAlmostEqual(f.estimate, 3.)
        self.assertAlmostEqual(f.bearing, 0.)
        self.assertEqual(f.point, f.aim[:2])

    def test_shallow_ankle_slope_is_checked_at_shoulder_depth(self):
        f = calibrated(2.)
        sight = f.sights[-1]
        # The camera is only 8 cm above the calibrated ankle plane.
        f.heights = sight.origin[2]-.08, f.heights[1]
        span = math.dist(sight.origin[:2], f.point)
        for factor in (1.20, .80):
            with self.subTest(factor=factor):
                foot = (*sight.foot[:2], -.08*factor/span)
                f.locate(replace(sight, foot=foot))
                self.assertAlmostEqual(f.estimate, 2.)

    def test_reject_inconsistent_ankle_height_bearing_and_range(self):
        f = calibrated()
        sight = f.sights[-1]
        x, y, z = sight.foot
        angle = math.atan2(y, x) + .10
        for foot in [(x, y, z*1.30), (x, y, z*.65),
                     (math.cos(angle), math.sin(angle), z)]:
            with self.subTest(foot=foot), self.assertRaisesRegex(ValueError, "脚踝"):
                f.locate(replace(sight, foot=foot))

    def test_ankle_check_limits_are_independent(self):
        # Drop, implied ankle range and shoulder range in metres. Each case
        # violates only one of the three depth/height limits.
        for drop, ankle_range, shoulder_range in (
                (.25, 1.60, 1.90),  # over 4 cm above/below the ankle plane
                (.08, 1.45, 1.85),  # over 25% of a small lens-to-ankle drop
                (.12, 3.65, 3.10)):  # >50 cm apart despite modest height error
            with self.subTest(drop=drop):
                f = calibrated()
                sight = f.sights[-1]
                f.heights = sight.origin[2]-drop, sight.origin[2]+shoulder_range*sight.ray[2]
                foot = (*sight.ray[:2], -drop/ankle_range)
                f.point = None
                with self.assertRaisesRegex(ValueError, "脚踝"):
                    f.locate(replace(sight, foot=foot))

    def test_reference_and_goal_are_independent_and_pose_corrected(self):
        f = calibrated(3., 2.5)
        self.assertAlmostEqual(f.estimate,3.)
        self.assertEqual(f.goal,2.5)
        for i in range(1,9):
            pose = (.02*i, 0., .025*i)
            target = (3.+.04*i,.05*i)
            see(f, target, 1.2+i*.15, i+3, pose, pan=3., pitch=-15.)
            self.assertFalse(f.problem)
            self.assertAlmostEqual(f.estimate, math.dist(pose[:2],target),delta=.002)
        pan, tilt = f.lamp_angles(Alignment(), (2.4,dict(ready=True,mm=100,height_referenced=True)), LIMITS,2.4)
        bx, by = rotate(target[0]-pose[0],target[1]-pose[1],-pose[2])
        self.assertAlmostEqual(pan, math.degrees(math.atan2(by-.014,bx-.071)),delta=.08)
        self.assertAlmostEqual(tilt+30, math.degrees(math.atan2(.74,math.hypot(bx-.071,by-.014))),delta=.04)

    def test_occlusion_multiple_people_stale_geometry_and_replacement_clear_reference(self):
        for failure in ("foot", "no_pose", "two", "timestamp", "face", "cropped", "crouch", "jump", "epoch", "gimbal"):
            with self.subTest(failure=failure):
                f = calibrated()
                obs, cam = frame(START, (3.,1.) if failure=="jump" else (3.,0.), 1.4, 4,
                                 shoulder_z=.40 if failure=="crouch" else .84)
                base = base_sample(START,1.4)
                if failure=="foot":
                    del obs["people"][0]["follow_points"]
                    base["requested_wheels"]=[75,75]
                if failure=="no_pose": obs["pose_available"]=False
                if failure=="two": obs["people"] *= 2
                if failure=="timestamp": obs["capture"]=.40
                if failure=="face": obs["target"]="face"
                if failure=="cropped": obs["people"][0]["follow_points"][1][1]=647.
                if failure=="epoch": base["odom_epoch"]=7
                if failure=="gimbal": cam[1]["enabled"]=[False,True]
                f.update(base,cam,obs,LAYOUT,0.,1.4,0.)
                self.assertIsNone(f.lock_id)
                self.assertTrue(f.problem)
                self.assertIsNone(f.aim)
                for i in range(4): see(f,(3.,0.),1.6+i*.1,i+10)
                self.assertIsNone(f.lock_id)
                self.assertIsNone(f.run_id)

    def test_stationary_pose_dropout_suspends_range_and_requires_same_position(self):
        for offset in (0.,.2):
            f=calibrated()
            obs,cam=frame(START,(3.,0.),1.6,4)
            del obs["people"][0]["follow_points"]
            for t in (1.6,2.,2.5):
                f.update(base_sample(START,t),(t,cam[1]),obs,LAYOUT,0.,t,0.)
                self.assertFalse(f.state()["ready"])
                self.assertIsNone(f.aim)
                self.assertIsNone(f.estimate)
                self.assertEqual(f.motion()[0],(0,0))
            see(f,(3.+offset,0.),2.6,6)
            self.assertEqual(f.lock_id,9 if not offset else None)
            self.assertIsNone(f.run_id)

    def test_repeated_missing_landmarks_expire_without_a_new_exposure(self):
        f=calibrated()
        for seq in range(5,17):
            t=1.3+seq*.18
            obs,cam=frame(START,(3.,0.),t,seq)
            del obs["people"][0]["follow_points"]
            f.update(base_sample(START,t),cam,obs,LAYOUT,0.,t,0.)
            self.assertFalse(f.state()["ready"])
        self.assertIsNone(f.lock_id)

    def test_three_exposures_stationary_operator_reference_and_finite_settings(self):
        f=PersonFollow()
        for i in range(4):
            base=see(f,(3.,0.),1.,1)
        with self.assertRaisesRegex(ValueError,"三次"): f.lock(3.,3.,1,base,1.)
        for i in (2,3):
            base=see(f,(3.,0.),1.+.1*i,i)
        for reference,goal in [(None,3.),(True,3.),(2.,float("inf")),(3.,1.)]:
            with self.assertRaises(ValueError): f.lock(reference,goal,1,base,1.3)
        with self.assertRaisesRegex(ValueError,"停稳"): f.lock(3.,3.,1,base|{"zero_pending":True},1.3)
        self.assertIsNone(f.lock_id)

    def test_a_closer_person_holds_and_a_person_at_the_side_is_faced_first(self):
        f=calibrated(2.,3.)
        self.assertEqual(f.motion()[0], (0,0))
        f.set_goal(1.5)
        for i in range(8):
            see(f,(2.,0.),1.3+i*.1,i+3,(0.,0.,.1*i))
        (l,r),status=f.motion()
        self.assertGreater(l,0)
        self.assertEqual(l,-r)
        self.assertIn("对准", status)

    def test_straight_turn_and_stationary_person_with_delayed_observations(self):
        x,y,yaw,errors,wheels=walking_course()
        self.assertGreater(x,1.)
        self.assertGreater(y,0.)
        self.assertGreater(math.degrees(yaw),12.)
        self.assertLess(max(map(abs,errors)),.34)
        self.assertLess(abs(errors[-1]),.18)
        self.assertEqual(wheels,(0,0))


def box_frame(distance, t, seq, cx=576., aspect=.36):
    # Fixed physical height and width. The landmark fixture above adds 34
    # constant pixels of padding, which makes it unsuitable for scale tests.
    h=800./distance
    bounds=[cx-aspect*h/2,324-h/2,cx+aspect*h/2,324+h/2]
    return dict(fresh=True,capture=t,sequence=seq,width=1152,height=648,target="person",
                pose_available=False,people=[dict(box=bounds,score=.82)])


class BoxRangeTests(unittest.TestCase):
    def test_december_misses_with_recorded_boxes_and_pose_history(self):
        root=Path(__file__).resolve().parents[2]/"outputs/experiment_review_20261206/raw"
        path=next(root.glob("20261206T203141Z-*.csv"),None)
        if not path:self.skipTest("optional Dec 6 recording absent")
        with path.open(encoding="utf-8-sig") as src:
            rows=[r for r in csv.DictReader(src) if r["row_type"]=="sample"]
        for loss,restored in ((90.2,True),(233.,False)):
            f=BoxFollow()
            for row in rows:
                relative=round(float(row["elapsed_s"])-loss,1)
                if not -1.5<=relative<=1.3:continue
                now=float(row["monotonic_s"])
                base=base_sample(START,float(row["odom_stamp_s"]),
                     odom_mm=[int(row["odom_x_mm"]),int(row["odom_y_mm"])],
                     heading_deg=float(row["heading_deg"]),odom_epoch=int(row["odom_epoch"]),
                     requested_wheels=[int(row["wheel_cmd_"+s+"_mm_s"]) for s in ("left","right")],
                     direction=row["base_direction"],zero_pending=row["zero_pending"]=="1",
                     last_zero_ack_s=float(row["last_zero_ack_s"] or 0))
                cam_stamp=float(row["camera_sample_s"])
                pos=tuple(float(row["camera_"+s+"_cmd_deg"]) for s in ("pan","tilt"))
                cam=cam_stamp,dict(position=pos,ready=True,enabled=[True,True])
                if relative<-.2:
                    f.base_pose(base,now)
                    f.camera_history.append((cam_stamp,pos))
                    continue
                # Only the selected box was logged. The original cutoff and
                # unrounded calibration are unavailable, so reconstruct scale
                # from the last range and box. No commands are sent in replay.
                people=[]
                if row["box_left_px"]:
                    box=[float(row["box_"+k+"_px"]) for k in ("left","top","right","bottom")]
                    people=[dict(box=box,score=float(row["detection_score"]))]
                obs=dict(capture=float(row["capture_s"]),sequence=int(row["frame_seq"]),fresh=True,
                         width=1152,height=648,people=people,person_percent=30)
                if relative==-.2:
                    f.base_pose(base,now)
                    f.camera_history.append((cam_stamp,pos))
                    s=f._observe(obs,LAYOUT,0.,now,0.)
                    f.sights.append(s)
                    f.scale=float(row["follow_estimated_m"])*s.height
                    f.aspect,f.reference_m,f.lock_id=s.aspect,1.5,7
                    f._locate(s)
                else:
                    f.update(base,cam,obs,LAYOUT,0.,now,0.)
                if relative==0.:
                    self.assertTrue(f.state()["recovering"])
                    self.assertIsNone(f.lock_id)
                if relative==.3 and restored:self.assertTrue(f.state()["ready"])
            self.assertEqual(f.lock_id is not None,restored)
            self.assertIsNone(f.run_id)
            self.assertNotEqual(f.lock_id,7)
            if not restored:self.assertIn("不符",f.note)

    def test_brief_miss_requires_two_distinct_consistent_frames_and_new_lock(self):
        f=self.locked()
        missing=dict(box_frame(2.,1.4,3),people=[])
        self.sample(f,1.4,3,obs=missing)
        self.assertIsNone(f.lock_id)
        self.assertIsNone(f.aim)
        self.assertFalse(f.state()["ready"])
        self.sample(f,1.45,3,obs=missing)
        found=box_frame(2.04,1.6,4)
        self.sample(f,1.6,4,obs=found)
        self.sample(f,1.65,4,obs=found)
        self.assertIsNone(f.lock_id)
        self.assertEqual(f.motion()[0],(0,0))
        self.sample(f,1.8,5,d=2.04)
        self.assertTrue(f.state()["ready"])
        self.assertIsNotNone(f.lock_id)
        self.assertNotEqual(f.lock_id,7)
        self.assertIsNone(f.run_id)
        self.assertAlmostEqual(f.estimate,2.04,delta=.01)

    def test_recovery_rejects_ambiguous_late_moved_or_unreferenced_target(self):
        for fault in ("late","jump","scale","tie","epoch","camera","stale","offline","shift"):
            with self.subTest(fault=fault):
                f=self.locked()
                self.sample(f,1.4,3,obs=dict(box_frame(2.,1.4,3),people=[]))
                self.assertTrue(f.state()["recovering"])
                t=2.8 if fault=="late" else 1.6
                obs=box_frame(2.,t,4)
                base=base_sample(START,t)
                if fault=="jump": obs=box_frame(2.,t,4,cx=830)
                if fault=="scale": obs=box_frame(2.5,t,4)
                if fault=="tie": obs["people"].append(dict(obs["people"][0]))
                if fault=="stale": obs["fresh"]=False
                if fault=="epoch": base["odom_epoch"]+=1
                if fault=="offline": base["online"]=False
                if fault=="shift": base["odom_mm"]=[600,0]
                self.sample(f,t,4,cam=fault!="camera",base=base,obs=obs)
                self.assertFalse(f.state()["recovering"])
                self.assertIsNone(f.scale)
                for n in (5,6):self.sample(f,t+.2*(n-4),n)
                self.assertIsNone(f.lock_id)
                self.assertIsNone(f.run_id)

    def test_recovery_ignores_pre_stop_and_repeated_exposures(self):
        f=self.locked()
        self.sample(f,1.4,3,obs=dict(box_frame(2.,1.4,3),people=[]))
        self.sample(f,1.5,4,base=base_sample(START,1.5,zero_pending=True))
        self.sample(f,1.55,4,obs=box_frame(2.,1.5,4))
        self.sample(f,1.7,5,base=base_sample(START,1.7,last_zero_ack_s=1.66),obs=box_frame(2.,1.6,5))
        self.assertEqual(f.state()["samples"],0)
        self.sample(f,1.9,6)
        self.assertIsNone(f.lock_id)
        self.sample(f,2.1,7)
        self.assertIsNotNone(f.lock_id)
        self.assertIsNone(f.run_id)

    def test_threshold_is_inclusive_and_drives_box_selection(self):
        for percent,score,accepted in [(45,.38,False),(35,.38,True),(30,.30,True),(90,.89,False),(100,1.,True),(1,.01,True),(20,.19,False)]:
            f=BoxFollow()
            obs=box_frame(2.,1.,1)
            obs["person_percent"]=percent
            obs["people"][0]["score"]=score
            self.sample(f,1.,1,obs=obs)
            self.assertEqual(bool(f.sights),accepted)

    def test_background_only_exposure_revokes_drive_lock_without_reusing_a_box(self):
        f=self.locked()
        obs=dict(box_frame(2.,1.4,3),people=[],best_person_score=.91,background_rejected=1)
        self.sample(f,1.4,3,obs=obs)
        self.assertIsNone(f.lock_id)
        self.assertIn("疑似背景",f.problem)
        self.assertEqual(f.motion()[0],(0,0))

    def test_filtered_out_exposure_revokes_drive_lock_even_with_a_raw_score(self):
        f=self.locked()
        obs=dict(box_frame(2.,1.4,3),people=[],best_person_score=.12,detector_percent=15,person_percent=25)
        self.sample(f,1.4,3,obs=obs)
        self.assertIsNone(f.lock_id)
        self.assertIn("未达检测最低分",f.problem)
        self.assertEqual(f.motion()[0],(0,0))

    def sample(self,f,t,seq,d=2.,cam=True,base=None,obs=None):
        camera=dict(ready=True,enabled=[cam,cam],position=[0.,-15.8] if cam else [None,None])
        base=base_sample(START,t) if base is None else base
        obs=obs if obs is not None else box_frame(d,t,seq)
        f.update(base,(t,camera),obs,LAYOUT,0.,t,0.)
        return base

    def locked(self):
        f=BoxFollow()
        base=self.sample(f,1.,1)
        f.request_calibration(2.,2.,7,base,1.)
        self.assertAlmostEqual(f.estimate,2.)
        self.assertIsNone(f.lock_id)
        self.assertEqual(f.motion()[0],(0,0))
        self.sample(f,1.2,2)
        self.assertEqual(f.lock_id,7)
        return f

    def test_no_model_needed_and_bad_pose_fields_are_ignored(self):
        f=self.locked()
        for i in range(1,8):
            d=2.+i*.1
            t=1.2+i*.2
            obs=box_frame(d,t,2+i)
            obs["people"][0].update(follow_points=[[0,0],[0,0]],pitch_anchor_y=0)
            obs["people"].insert(0,dict(box=[0,0,200,648],score=.73))
            self.sample(f,t,i+2,obs=obs)
            self.assertAlmostEqual(f.estimate,d,delta=.005)
            self.assertIsNone(f.run_id)
        self.assertEqual(f.motion()[0],(75,75))

    def test_pose_unavailable_allows_preview_never_auto_arms(self):
        f=BoxFollow()
        base=self.sample(f,1.,1,cam=False)
        f.request_calibration(2.,2.,11,base,1.)
        self.sample(f,1.2,2,cam=False)
        self.assertTrue(f.state()["preview_only"])
        self.assertIn("回中",f.problem)
        self.sample(f,1.4,3,2.2)
        self.assertAlmostEqual(f.estimate,2.2)
        self.assertIsNone(f.lock_id)
        self.assertIsNone(f.aim)
        self.assertEqual(f.motion()[0],(0,0))

    def test_small_box_jitter_does_not_steer_and_clear_offset_turns(self):
        f=self.locked()
        f.set_goal(1.5)
        self.sample(f,1.4,3,obs=box_frame(2.,1.4,3,cx=579))
        self.assertEqual(f.motion()[0],(75,75))
        self.sample(f,1.6,4,obs=box_frame(2.,1.6,4,cx=624))
        left,right=f.motion()[0]
        self.assertGreater(left,right)

    def test_cancel_and_timeout_never_complete_on_later_boxes(self):
        for cancel in (True,False):
            f=BoxFollow()
            b=self.sample(f,1.,1)
            f.request_calibration(2.,2.,19,b,1.)
            if cancel: f.release()
            for i in range(5): self.sample(f,(1.2 if cancel else 14.)+.2*i,i+2)
            self.assertIsNone(f.lock_id)
            self.assertIsNone(f.estimate)
            self.assertIsNone(f.run_id)
            self.assertFalse(f.pending)

    def test_repeated_frame_no_confirmation_camera_loss_and_epoch_change(self):
        f=BoxFollow()
        base=self.sample(f,1.,1)
        f.request_calibration(2.,2.,7,base,1.)
        for i in range(12):
            self.sample(f,1.+i*.025,1,obs=box_frame(2.,1.,1))
        self.assertIsNone(f.lock_id)
        for fault in ("edge","switch","pose","epoch","shape","late","offline"):
            with self.subTest(fault=fault):
                f=self.locked()
                obs=box_frame(2.,1.4,3)
                base=base_sample(START,1.4)
                if fault=="edge": obs["people"][0]["box"][3]=648
                if fault=="switch": obs["people"].append(dict(score=.95,box=[100,124,250,524]))
                if fault=="epoch": base["odom_epoch"]+=1
                if fault=="shape": obs["people"][0]["box"]=[431,124,721,524]
                if fault=="late": obs["capture"]=.4
                if fault=="offline": base["online"]=False
                self.sample(f,1.4,3,cam=fault!="pose",base=base,obs=obs)
                self.assertIsNone(f.lock_id)
                self.assertIsNone(f.aim)
                self.assertEqual(f.motion()[0],(0,0))

    def test_replay_h_boxes_without_any_landmarks(self):
        root=Path(__file__).resolve().parents[2]/"outputs/experiment_H_20261204/raw"
        if not root.is_dir(): self.skipTest("optional experiment H recordings are absent")
        for name in ("ref200","test165","test235","far235"):
            data=json.loads((root/(name+".json")).read_text(encoding="utf-8-sig"))
            f=BoxFollow()
            for i,row in enumerate(data["rows"]):
                t=1.+i*.4
                obs=box_frame(2.,t,i)
                obs["people"]=[dict(box=p["box"],score=p["score"]) for p in row["people"]]
                base=self.sample(f,t,i,obs=obs)
                if i==0: f.request_calibration(int(name[-3:])/100.,2.,8,base,t)
                if name=="far235":
                    self.assertIsNone(f.lock_id)
                    self.assertIn("边缘",f.problem)
                elif i:
                    self.assertEqual(f.lock_id,8,f.problem)
                    self.assertIsNone(f.run_id)


class ConsoleTests(fixtures.IsolatedConsole):
    def test_link_loss_takes_priority_over_an_exposure_wait(self):
        lock=self.lock()
        self.start(lock)
        with self.app.lock:
            f=self.app.follow
            f.problem="等待下一次曝光"
            self.app.tick_follow(f,dict(online=False))
            self.assertIsNone(f.run_id)
            self.assertIn("底盘已断流",f.note)
        fixtures.until(lambda:self.port.wheels==(0,0))

    def test_changing_only_detector_clears_lock_and_rejects_invalid_pairs(self):
        import tempfile
        import vision
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as td,patch.object(vision,"PERSON_SETTING",Path(td)/"test.json"):
            self.app.vision.person_percent=30
            for d,p in [(0,30),(True,30),(1.5,30),(31,30),(1,0),(1,101),(None,30)]:
                self.assertEqual(self.act("person_confidence",detector_percent=d,percent=p)[0],400)
            self.lock()
            self.assertEqual(self.act("person_confidence",detector_percent=15,percent=30)[0],200)
            self.assertIsNone(self.app.follow.lock_id)
            self.assertEqual(self.app.vision.apply_person_percent.call_args.args[2],15)
            self.assertEqual(self.act("person_confidence",detector_percent=1,percent=1)[0],200)
            self.assertEqual(self.port.wheels,(0,0))

    def test_only_owner_can_apply_valid_threshold_and_never_during_a_run(self):
        import tempfile
        import vision
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as td,patch.object(vision,"PERSON_SETTING",Path(td)/"test.json"):
            self.app.vision.person_percent=45
            self.assertEqual(self.command(self.app,"bad",1,"person_confidence",percent=35)[0],409)
            for value in (None,0,29,101,True,"35",30.5):
                self.assertEqual(self.act("person_confidence",percent=value)[0],400)
            lock=self.lock()
            self.start(lock)
            self.assertEqual(self.act("person_confidence",percent=35)[0],409)
            self.app.vision.apply_person_percent.assert_not_called()
            self.assertEqual(self.act("drive_stop")[0],200)
            self.assertEqual(self.act("person_confidence",percent=35)[0],200)
            self.app.vision.apply_person_percent.assert_called_once()
            self.assertIsNone(self.app.follow.lock_id)
            self.assertEqual(self.port.wheels,(0,0))
            self.assertFalse(list(Path(td).iterdir()))

    def test_console_uses_box_when_pose_model_is_missing_and_feet_are_never_detected(self):
        self.assertEqual(self.act("base_mode",mode="follow")[0],200)
        self.assertEqual(self.app.follow.state()["range_method"],"box_scale")
        self.assertEqual(self.act("follow_lock",reference_m=3.,distance_m=2.)[0],200)
        seq=self.seq
        fixtures.until(lambda:self.app.follow.lock_id==seq)
        self.assertAlmostEqual(self.app.follow.estimate,3.,delta=.02)
        self.assertEqual(self.port.wheels,(0,0))
        self.start(seq)
        fixtures.until(lambda:self.port.wheels!=(0,0))
        self.visible=False
        fixtures.until(lambda:self.app.follow.run_id is None and self.port.wheels==(0,0))
        self.assertIsNone(self.app.follow.lock_id)

    def test_offline_preview_rejects_start_and_lamp_even_with_the_request_number(self):
        self.assertEqual(self.act("base_mode",mode="follow")[0],200)
        from unittest.mock import patch
        with patch.object(self.base,"snapshot",return_value=dict(online=False,direction=None,zero_pending=False)):
            fixtures.until(lambda:self.app.follow.stationary)
            self.assertEqual(self.act("follow_lock",reference_m=3.,distance_m=2.)[0],200)
            seq=self.seq
            fixtures.until(lambda:self.app.follow.state()["preview_only"])
            self.assertEqual(self.act("follow_start",lock_id=seq,speed=75)[0],409)
            self.assertNotEqual(self.act("lamp_sync",mode="follow",lock_id=seq)[0],200)
            self.assertEqual(self.port.wheels,(0,0))
        fixtures.until(lambda:not self.app.follow.stationary)
        self.assertIsNone(self.app.follow.lock_id)
        self.assertIsNone(self.app.follow.estimate)

    def test_early_calibration_click_collects_in_background_but_never_drives(self):
        self.visible=False
        self.assertEqual(self.act("base_mode",mode="follow")[0],200)
        self.assertEqual(self.act("follow_lock",reference_m=3.,distance_m=2.)[0],200)
        seq=self.seq
        self.assertTrue(self.app.follow.state()["calibrating"])
        self.assertEqual(self.act("follow_start",lock_id=seq,speed=75)[0],409)
        self.visible=True
        fixtures.until(lambda:self.app.follow.lock_id==seq)
        self.assertIsNone(self.app.follow.run_id)
        self.assertEqual(self.port.wheels,(0,0))

    def setUp(self):
        self.port=fixtures.VirtualPort()
        self.base=self.virtual_base(lambda *a,**kw:self.port)
        self.x, self.visible = 3., True
        cam,vision,lamp,lift=(Mock() for _ in range(4))
        cam.layout=LAYOUT
        cam.state.return_value=frame(START,(3.,0.),1.,1,pan=0.)[1][1]
        lamp.ready.return_value, lamp.limits=True,LIMITS
        lift.state.return_value=dict(ready=True,mm=0,height_referenced=True)
        self.app=self.console(Roomba=self.base,CameraHead=cam,LightHead=lamp,Lift=lift,Vision=vision)
        def observation():
            seq=math.floor(time.monotonic()*12)
            obs=box_frame(self.x,seq/12,seq)
            if not self.visible: obs["people"]=[]
            return obs
        vision.observation.side_effect=observation
        vision.mode,vision.target="follow","person"
        vision.detector_percent=30
        fixtures.until(lambda:self.base.snapshot()["online"])
        self.token,self.seq=self.app.claim("pc"),0

    def act(self, action, **fields):
        self.seq+=1
        return self.command(self.app,self.token,self.seq,action,**fields)

    def lock(self, goal=2.5):
        self.assertEqual(self.act("base_mode",mode="follow")[0],200)
        fixtures.until(lambda:self.app.follow.state()["ready"])
        self.assertEqual(self.act("follow_lock",reference_m=3.,distance_m=goal)[0],200)
        self.assertEqual(self.port.wheels,(0,0))
        self.assertIsNone(self.app.follow.run_id)
        return self.app.follow.lock_id

    def start(self, lock):
        self.assertEqual(self.act("follow_start",lock_id=lock,speed=75)[0],200)
        return self.seq

    def test_still_preview_pause_light_and_stale_run_cannot_restart(self):
        lock=self.lock()
        self.assertFalse(any(p[0]==145 and p[1:5]!=bytes(4) for p in self.port.events))
        self.assertEqual(self.act("press_clean")[0],409)
        self.assertEqual(self.act("drive",direction="forward",speed=75)[0],409)
        self.assertEqual(self.act("lamp_sync",mode="follow",lock_id=lock)[0],200)
        fixtures.until(lambda:self.app.lamp.aim.called)
        run=self.start(lock)
        fixtures.until(lambda:self.port.wheels==(75,75))
        self.assertEqual(self.act("follow_keepalive",lock_id=lock,run_id=run)[0],200)
        self.assertEqual(self.act("drive_stop")[0],200)
        self.assertEqual(self.port.wheels,(0,0))
        self.assertFalse(self.base.snapshot()["zero_pending"])
        self.assertEqual(self.app.lamp_sync.subject,"follow")
        self.assertEqual(self.act("follow_keepalive",lock_id=lock,run_id=run)[0],409)
        self.assertEqual(self.act("follow_goal",lock_id=lock,distance_m=3.5)[0],200)
        self.assertEqual(self.app.follow.state()["motion"],"人靠近，原地等待")
        self.assertEqual(self.act("follow_unlock")[0],200)
        self.assertIsNone(self.app.lamp_sync)

    def test_person_selection_requires_pause_and_retires_calibration(self):
        lock=self.lock()
        self.start(lock)
        self.assertEqual(self.act("person_selection",selection="locked")[0],409)
        self.assertFalse(self.app.vision.select_person.called)
        self.assertEqual(self.act("drive_stop")[0],200)
        self.assertEqual(self.act("person_selection",selection="locked")[0],200)
        self.app.vision.select_person.assert_called_once_with("locked")
        self.assertIsNone(self.app.follow.lock_id)
        self.assertEqual(self.act("follow_start",lock_id=lock,speed=75)[0],409)
        self.assertEqual(self.port.wheels,(0,0))

    def test_lost_run_pulses_stop_even_while_owner_heartbeats_continue(self):
        lock=self.lock()
        run=self.start(lock)
        fixtures.until(lambda:self.port.wheels!=(0,0))
        self.app.heartbeat("pc",{"lease":self.token})
        fixtures.until(lambda:self.app.follow.run_id is None and self.port.wheels==(0,0),.95)
        self.assertEqual(self.act("follow_keepalive",lock_id=lock,run_id=run)[0],409)
        self.assertEqual(self.app.owner,"pc")

    def test_cached_observation_brakes_even_with_live_keepalives_and_never_restarts(self):
        lock=self.lock()
        run=self.start(lock)
        fixtures.until(lambda:self.port.wheels!=(0,0))
        vision=self.app.vision
        obs=vision.observation()
        vision.observation.side_effect=None
        vision.observation.return_value=obs
        deadline=time.monotonic()+1.25
        while self.app.follow.run_id is not None and time.monotonic()<deadline:
            self.act("follow_keepalive",lock_id=lock,run_id=run)
            time.sleep(.09)
        fixtures.until(lambda:self.port.wheels==(0,0) and self.app.follow.run_id is None)
        self.assertEqual(self.app.follow.lock_id,lock)
        self.assertNotEqual(self.act("follow_start",lock_id=lock,speed=75)[0],200)
        self.assertEqual(self.port.wheels,(0,0))
        fixtures.until(lambda:self.app.follow.lock_id is None)

    def test_normal_spacing_stop_confirms_zero_and_same_run_can_follow_again(self):
        lock=self.lock(3.)
        run=self.start(lock)
        for position in (3.,3.10,3.20,3.29):
            self.x=position
            self.assertEqual(self.act("follow_keepalive",lock_id=lock,run_id=run)[0],200)
            time.sleep(.12)
        fixtures.until(lambda:self.port.wheels!=(0,0))
        for position in (3.19,3.09,3.02,2.94,2.84):
            self.x=position
            self.assertEqual(self.act("follow_keepalive",lock_id=lock,run_id=run)[0],200)
            time.sleep(.12)
        fixtures.until(lambda:self.port.wheels==(0,0) and not self.base.snapshot()["zero_pending"])
        self.assertEqual(self.app.follow.run_id,run)
        self.assertIn("靠近",self.app.follow.motion()[1])
        for position in (2.95,3.05,3.15,3.25):
            self.x=position
            self.assertEqual(self.act("follow_keepalive",lock_id=lock,run_id=run)[0],200)
            time.sleep(.12)
        fixtures.until(lambda:self.port.wheels!=(0,0))
        self.assertEqual(self.post(self.app,"stop",{},identity="phone")[0],200)
        self.assertIsNone(self.app.follow)
        self.assertEqual(self.port.wheels,(0,0))

    def test_camera_release_ends_both_vehicle_permission_and_lamp(self):
        lock=self.lock()
        self.assertEqual(self.act("lamp_sync",mode="follow",lock_id=lock)[0],200)
        self.start(lock)
        fixtures.until(lambda:self.port.wheels!=(0,0))
        self.assertEqual(self.act("head_stop",head="camera")[0],200)
        self.assertIsNone(self.app.lamp_sync)
        self.assertIsNone(self.app.follow.run_id)
        self.assertIsNone(self.app.follow.lock_id)
        self.assertEqual(self.port.wheels,(0,0))

    def test_near_sensor_and_disappearing_box_latch_until_explicit_action(self):
        lock=self.lock()
        run=self.start(lock)
        fixtures.until(lambda:self.port.wheels!=(0,0))
        self.port.values[45]=32
        fixtures.until(lambda:self.app.follow.run_id is None and self.port.wheels==(0,0))
        self.port.values[45]=0
        fixtures.until(lambda:self.app.outputs["base"].stopping is None and not self.base.snapshot()["follow_guard"])
        self.assertEqual(self.app.follow.lock_id,lock)
        self.assertEqual(self.act("follow_keepalive",lock_id=lock,run_id=run)[0],409)
        self.start(lock)
        fixtures.until(lambda:self.port.wheels!=(0,0))
        self.visible=False
        fixtures.until(lambda:self.app.follow.run_id is None and self.port.wheels==(0,0))
        self.visible=True
        fixtures.until(lambda:self.app.follow.state()["ready"])
        recovered=self.app.follow.lock_id
        self.assertIsNotNone(recovered)
        self.assertNotEqual(recovered,lock)
        self.assertIsNone(self.app.follow.run_id)
        self.assertEqual(self.port.wheels,(0,0))
        self.assertEqual(self.act("follow_start",lock_id=lock,speed=75)[0],409)
        self.assertEqual(self.act("follow_keepalive",lock_id=lock,run_id=run)[0],409)
        self.start(recovered)
        fixtures.until(lambda:self.port.wheels!=(0,0))

    def test_lease_handoff_and_mode_change_discard_old_follow(self):
        lock=self.lock()
        run=self.start(lock)
        fixtures.until(lambda:self.port.wheels!=(0,0))
        self.assertEqual(self.act("base_mode",mode="arc")[0],200)
        self.assertIsNone(self.app.follow)
        self.assertEqual(self.port.wheels,(0,0))
        self.assertEqual(self.act("follow_keepalive",lock_id=lock,run_id=run)[0],409)
        lock=self.lock()
        self.start(lock)
        fixtures.until(lambda:self.port.wheels!=(0,0))
        self.app.expire(self.app.last_seen+3.)
        self.app.claim("phone")
        self.assertEqual(self.app.snapshot("phone")["base_mode"],"manual")
        self.assertEqual(self.port.wheels,(0,0))
