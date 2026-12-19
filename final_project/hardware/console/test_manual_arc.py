"""Manual orbit tests with a projected stationary subject and a virtual OI serial port."""
import math
import time
import unittest
from unittest.mock import Mock

import test_controls as fixtures
from camera_to_head import HEAD_X_MM, HEAD_Y_MM, transforms
from lamp_sync import Alignment
from manual_arc import HOLD_TIME, ManualArc, exposure_pose, rotate
from roomba import WHEEL_SPAN_MM, obstacle


LAYOUT = {"tracking_calibration": {"size_px": [1152, 648], "matrix": [[8.3, -.06], [.82, -9.18]]}}
LIMITS = [[-135, 135], [-90, 60]]
START = (0., 0., 0.)
PERSON = (3., 0., .2)


def base_sample(pose, now, **fields):
    x, y, yaw = pose
    return dict(online=True, odom_stamp=now, odom_epoch=1,
                odom_mm=[round(x*1000), round(y*1000)], heading_deg=round(math.degrees(yaw), 1),
                direction=None, requested_wheels=[0, 0], zero_pending=False) | fields


def project(pose, person, now, seq, pan=None, pitch=0.):
    # Render a known world point into the camera. Only its 2-D box/anchor goes into the controller.
    bx, by = rotate(person[0]-pose[0], person[1]-pose[1], -pose[2])
    if pan is None:
        pan = min(78., max(-78., math.degrees(math.atan2(by, bx))))
    matrix = transforms(camera_pan=pan, camera_tilt=-pitch)["C_from_H"]
    point = (1000*bx-HEAD_X_MM, 1000*by-HEAD_Y_MM, 1000*person[2], 1.)
    u, v, z = (sum(a*b for a, b in zip(row, point)) for row in matrix[:3])
    focal = 8.3*180/math.pi
    px, py = 576+focal*u/z, 324+focal*v/z
    height = 500_000/z
    box = [px-.15*height, py-.4*height, px+.15*height, py+.6*height]
    obs = dict(fresh=True, sequence=seq, capture=now, target="person", width=1152, height=648,
               people=[dict(score=.9, box=box, pitch_anchor_y=py)])
    return obs, (now, dict(ready=True, enabled=[True, True], position=[pan, pitch]))


def observe(arc, pose, person, now, seq):
    obs, camera = project(pose, person, now, seq)
    base = base_sample(pose, now)
    arc.update(base, camera, obs, LAYOUT, 0., now, 0.)
    return base


def locked_arc(person=PERSON, radius=3.):
    arc = ManualArc()
    for i in range(3):
        now = 1.+i*.1
        base = observe(arc, START, person, now, i)
    arc.lock(radius, 10, base, now)
    return arc


def simulate_lap(radius, direction):
    person = (radius, 0., .1)
    arc = locked_arc(person, radius)
    x, y, yaw = START
    dt, speed = .15, 150
    max_error = 0.
    for i in range(2400):
        now = 1.3+i*dt
        observe(arc, (x, y, yaw), person, now, i+3)
        if arc.problem:
            raise AssertionError(arc.problem)
        if abs(arc.sweep) >= 365:
            return arc.sweep, max_error
        left, right = arc.wheels(direction, speed)
        if max(abs(left), abs(right)) > speed:
            raise AssertionError("wheel speed exceeded the selected speed")
        delta = (right-left)/WHEEL_SPAN_MM*dt
        travel = (right+left)/2000*dt
        x += travel*math.cos(yaw+delta/2)
        y += travel*math.sin(yaw+delta/2)
        yaw += delta
        max_error = max(max_error, abs(math.hypot(x-radius, y)-radius))
    raise AssertionError("orbit did not complete")


class GeometryTests(unittest.TestCase):
    def test_alignment_drops_forward_feedforward(self):
        # At 1.5 m and 150 mm/s, the old forward-motion feedforward
        # nearly cancels a 5.2 degree turn even though translation is zero.
        arc=locked_arc((1.5,0.,.1),1.5)
        observe(arc,(0.,0.,math.radians(-84.8)),(1.5,0.,.1),1.4,4)
        left,right=arc.wheels("ccw",150)
        self.assertEqual(left,-right)
        self.assertGreater(left,5)

    def test_camera_lag_slows_alignment_when_turning_away(self):
        arc=locked_arc()
        nominal=arc.wheels("ccw",75)
        pose=(0.,0.,math.radians(-25))
        obs,cam=project(pose,PERSON,1.5,4,pan=0.)
        arc.update(base_sample(pose,1.5),cam,obs,LAYOUT,0.,1.5,0.)
        self.assertFalse(arc.problem)
        left,right=arc.wheels("ccw",75)
        self.assertEqual(left,-right)
        self.assertTrue(0 < left < nominal[0]/2,(nominal,left))

    def test_stalled_camera_needs_a_new_press_but_can_turn_towards_target(self):
        arc=locked_arc()
        pose=(0.,0.,math.radians(-38))
        obs,cam=project(pose,PERSON,1.5,4,pan=0.)
        arc.update(base_sample(pose,1.5),cam,obs,LAYOUT,0.,1.5,0.)
        self.assertFalse(arc.problem)
        with self.assertRaisesRegex(ValueError,"相机落后"):
            arc.wheels("ccw",75)
        self.assertGreater(arc.wheels("cw",75)[1],0)

    def test_delayed_four_fps_camera_reaches_tangent_in_both_directions(self):
        # Camera reports commands at 20 Hz, with images 550–750 ms old.
        # Simulate a slow pan correction of at most 12 degrees once a second.
        for mode in ("cw","ccw"):
            arc=locked_arc()
            yaw=pan=0.
            frame,_=project(START,PERSON,1.2,2,pan=pan)
            frames={0:frame}
            for i in range(1,401):
                now=1.2+.05*i
                pose=(0.,0.,yaw)
                cam=(now,dict(position=[pan,0.],ready=True,enabled=[True,True]))
                if i%5==0:
                    frames[i]=project(pose,PERSON,now,2+i,pan=pan)[0]
                if i>11:frame=frames[(i-11)//5*5]
                # An adjustment made after exposure takes effect next step.
                if i%20==0:
                    l,_,r,_=frame["people"][0]["box"]
                    pan=max(-78.,min(78.,pan+max(-12.,min(12.,(576-(l+r)/2)/8.3))))
                arc.update(base_sample(pose,now),cam,frame,LAYOUT,0.,now,0.)
                self.assertFalse(arc.problem)
                left,right=arc.wheels(mode,75)
                if left>0 and right>0:break
                yaw+=(right-left)*.05/WHEEL_SPAN_MM
            else:
                self.fail("failed to leave alignment with a delayed camera")
            self.assertAlmostEqual(abs(math.degrees(yaw)),90,delta=5.1)
            self.assertAlmostEqual(arc.sweep,0,delta=.01)

    def test_arc_uses_same_person_percent_as_camera(self):
        for threshold,accepted in ((45,False),(35,True)):
            arc=ManualArc()
            obs,camera=project(START,PERSON,1.,1)
            obs["person_percent"]=threshold
            obs["people"][0]["score"]=.38
            arc.update(base_sample(START,1.),camera,obs,LAYOUT,0.,1.,0.)
            self.assertEqual(bool(arc.sights),accepted)

    def test_exposure_between_pose_polls_interpolates_through_yaw_wrap(self):
        base = [(1., (0., 1., math.radians(179))), (1.1, (.02, 1., math.radians(-179)))]
        x, _, yaw = exposure_pose(base, 1.05, yaw_index=2)
        self.assertAlmostEqual(x, .01)
        self.assertAlmostEqual(abs(math.degrees(yaw)), 180.)
        for actual, expected in zip(exposure_pose([(1., (65., -8.)), (1.1, (75., -4.))], 1.05), (70., -6.)):
            self.assertAlmostEqual(actual, expected)

    def test_continuous_laps_and_curvature_at_both_radius_limits(self):
        for radius, direction in [(1.5, "cw"), (3., "ccw"), (3.5, "cw")]:
            with self.subTest(radius=radius, direction=direction):
                sweep, error = simulate_lap(radius, direction)
                self.assertGreaterEqual(sweep if direction == "ccw" else -sweep, 365)
                self.assertLess(error, .025)

    def test_heading_change_has_no_sweep_and_reversal_turns_towards_person(self):
        arc = locked_arc()
        left, right = arc.wheels("ccw", 25)
        self.assertEqual(left, -right)
        self.assertGreater(left, 0)
        for i in range(1, 91):
            observe(arc, (0., 0., math.radians(-i)), PERSON, 1.3+i*.1, i+3)
        self.assertEqual(arc.sweep, 0.)
        self.assertFalse(arc.problem)
        self.assertTrue(all(v > 0 for v in arc.wheels("ccw", 80)))
        left, right = arc.wheels("cw", 80)
        self.assertEqual(left, -right)
        self.assertGreater(right, 0)

    def test_off_axis_body_anchor_and_current_lift_height_determine_beam(self):
        person = (3*math.cos(.18), 3*math.sin(.18), .32)
        arc = ManualArc()
        for i in range(3):
            now = 1.+i*.1
            obs, camera = project(START, person, now, i, pan=-8, pitch=-6)
            base = base_sample(START, now)
            arc.update(base, camera, obs, LAYOUT, 0., now, 0.)
        arc.lock(3., 4, base, now)
        for actual, expected in zip(arc.aim, person):
            self.assertAlmostEqual(actual, expected)
        mount = Alignment()
        lift = (now, dict(ready=True, mm=150, height_referenced=True))
        pan, tilt = arc.lamp_angles(mount, lift, LIMITS, now)
        dx, dy = person[0]-HEAD_X_MM/1000, person[1]-HEAD_Y_MM/1000
        self.assertAlmostEqual(pan, math.degrees(math.atan2(dy, dx)))
        self.assertAlmostEqual(mount.beam_elevation(tilt), math.degrees(math.atan2(.17, math.hypot(dx, dy))))
        with self.assertRaisesRegex(ValueError, "限位"):
            arc.lamp_angles(mount, lift, [[-5, 5], LIMITS[1]], now)
        with self.assertRaisesRegex(ValueError, "高度"):
            arc.lamp_angles(mount, (now, dict(ready=True)), LIMITS, now)
        self.assertEqual(arc.radius, 3.)

    def test_radius_adjustment_keeps_original_center_and_requires_repositioning(self):
        first = locked_arc()
        adjusted = ManualArc((first.epoch, first.center))
        for i in range(3):
            base = observe(adjusted, START, PERSON, 2.+i*.1, i+10)
        with self.assertRaisesRegex(ValueError, "新实测半径"):
            adjusted.lock(2., 12, base, 2.2)
        moved = (1., 0., 0.)
        base = observe(adjusted, moved, PERSON, 2.3, 13)
        with self.assertRaisesRegex(ValueError, "停稳"):
            adjusted.lock(2., 15, base, 2.3)
        for i in range(3):
            base = observe(adjusted, moved, PERSON, 2.4+i*.1, i+14)
        adjusted.lock(2., 18, base, 2.6)
        self.assertEqual(adjusted.center, first.center)
        self.assertAlmostEqual(adjusted.estimate, 2.)
        self.assertEqual(adjusted.sweep, 0.)

    def test_reversing_from_side_of_wide_frame_keeps_person_on_the_visible_side(self):
        arc = locked_arc()
        for i, (bearing, direction) in enumerate([(115, "cw"), (-115, "ccw")]):
            arc.aligning = True
            observe(arc, (0., 0., math.radians(-bearing)), PERSON, 1.3+i*.1, i+3)
            self.assertFalse(arc.problem)
            left, right = arc.wheels(direction, 80)
            self.assertEqual(left, -right)
            self.assertGreater(right*bearing, 0)

    def test_radius_feedback_corrects_an_offset_in_either_direction(self):
        for offset in (-.10, .10):
            arc = locked_arc()
            x, y, yaw = offset, 0., -math.pi/2
            for i in range(180):
                observe(arc, (x, y, yaw), PERSON, 2.+i*.1, 10+i)
                self.assertFalse(arc.problem)
                left, right = arc.wheels("ccw", 120)
                delta = (right-left)/WHEEL_SPAN_MM*.1
                travel = (right+left)/2000*.1
                x += travel*math.cos(yaw+delta/2)
                y += travel*math.sin(yaw+delta/2)
                yaw += delta
            self.assertLess(abs(math.hypot(x-3., y)-3.), .015)

    def test_three_unique_stable_exposures_and_stopped_axle_required(self):
        arc = ManualArc()
        base = observe(arc, START, PERSON, 1., 1)
        for _ in range(4):
            observe(arc, START, PERSON, 1., 1)
        with self.assertRaisesRegex(ValueError, "三次"):
            arc.lock(3., 10, base, 1.)
        observe(arc, START, (3., .5, .2), 1.1, 2)
        base = observe(arc, START, PERSON, 1.2, 3)
        with self.assertRaisesRegex(ValueError, "稳定"):
            arc.lock(3., 10, base, 1.2)
        for i in range(2):
            base = observe(arc, START, PERSON, 1.3+i*.1, i+4)
        with self.assertRaisesRegex(ValueError, "停稳"):
            arc.lock(3., 10, base | dict(requested_wheels=[20, 20]), 1.4)
        for radius in (1.49, 3.51, True, float("nan")):
            with self.assertRaisesRegex(ValueError, "实测半径"):
                arc.lock(radius, 10, base, 1.4)
        arc.lock(3., 10, base, 1.4)
        with self.assertRaisesRegex(ValueError, "解锁"):
            arc.lock(2., 11, base, 1.4)

    def test_out_of_date_time_skew_ambiguity_and_moved_person(self):
        for case in ("stale", "skew", "ambiguous", "hidden", "shift", "size", "released"):
            with self.subTest(case=case):
                arc = locked_arc()
                center = arc.center
                now = 3.
                obs, camera = project(START, (3., .5, .2) if case == "shift" else PERSON, now, 5)
                if case == "stale": obs["capture"] -= .9
                if case == "skew": obs["capture"] -= .3
                if case == "ambiguous": obs["people"] *= 2
                if case == "hidden": obs["people"] = []
                if case == "size": obs["people"][0]["box"][1:4:2] = [5., 620.]
                if case == "released": camera[1]["enabled"] = [True, False]
                arc.update(base_sample(START, now), camera, obs, LAYOUT, 0., now, 0.)
                self.assertTrue(arc.problem)
                self.assertIsNone(arc.aim)
                self.assertEqual(arc.center, center)
                self.assertFalse(arc.state()["ready"])

    def test_loss_of_odometry_or_radius_violation_invalidates_existing_lock(self):
        for fields in ({"online":False}, {"odom_epoch":2}, {"odom_mm":[300, 0]}):
            with self.subTest(fields=fields):
                arc = locked_arc()
                obs, cam = project(START, PERSON, 2., 6)
                arc.update(base_sample(START, 2., **fields), cam, obs, LAYOUT, 0., 2., 0.)
                self.assertTrue(arc.invalid_lock)
                observe(arc, START, PERSON, 2.1, 7)
                self.assertRegex(arc.problem, "重新量距")


class ArcDropoutTests(unittest.TestCase):
    def setUp(self):
        self.a=locked_arc()
        self.a.hold,self.a.direction,self.a.speed,self.a.deadline=11,"ccw",75,3.

    def sample(self,now,seq,seen=False,capture=None,**changes):
        obs,cam=project(START,PERSON,now,seq)
        if not seen:
            obs.update(people=[],arc_box_check="missing")
        if capture is not None:
            obs["capture"]=capture
        self.a.update(base_sample(START,now),cam,obs|changes,LAYOUT,0.,now,0.)

    def test_last_valid_result_covers_a_miss_then_refreshes_on_new_exposure_only(self):
        a=self.a
        observe(a,START,PERSON,1.3,3)
        last=a.aim
        self.sample(1.45,4)
        self.assertFalse(a.problem)
        self.assertTrue(a.state()["using_last"])
        self.assertEqual((a.last_capture,a.aim),(1.3,last))
        self.assertAlmostEqual(a.motion_until,1.80)
        self.sample(1.65,5)
        self.assertAlmostEqual(a.motion_until,1.80)
        self.sample(1.75,6,seen=True)
        self.assertFalse(a.state()["using_last"])
        self.assertAlmostEqual(a.motion_until,2.25)
        self.sample(1.91,6,seen=True,capture=1.75)
        self.assertAlmostEqual(a.motion_until,2.25)
        self.sample(2.249,7)
        self.assertFalse(a.problem)
        self.sample(2.25,8)
        self.assertRegex(a.problem,"0.5")
        self.assertFalse(a.state()["ready"])
        self.assertIsNone(a.aim)

    def test_a_late_positive_cannot_restore_an_expired_press(self):
        self.sample(1.38,4)
        self.sample(1.71,5,seen=True)
        self.assertTrue(self.a.problem)
        self.assertFalse(self.a.state()["ready"])

    def test_missing_does_not_hide_invalid_data_or_authorize_a_new_press(self):
        a=self.a
        self.sample(1.35,4)
        self.assertFalse(a.problem)
        a.release()
        self.assertFalse(a.state()["ready"])
        self.assertFalse(a.state()["using_last"])
        for fields in (dict(fresh=False),dict(arc_box_check="unconfirmed"),dict(target="face"),
                       dict(selection="locked",track_state="ambiguous"),dict(width=200),
                       dict(capture=1.19),dict(people=None)):
            with self.subTest(fields=fields):
                self.setUp()
                self.sample(1.40,5,**fields)
                self.assertTrue(self.a.problem)
                self.assertFalse(self.a.state()["using_last"])

    def test_earlier_detection_cannot_replace_a_newer_miss(self):
        self.sample(1.39,5)
        self.sample(1.42,4,seen=True,capture=1.35)
        self.assertTrue(self.a.problem)
        self.assertFalse(self.a.state()["ready"])

    def test_low_score_bridges_but_invalid_position_fails_without_grace(self):
        self.sample(1.31,3,people=[dict(score=.21,box=[200,100,320,390])])
        self.assertTrue(self.a.state()["using_last"])
        self.sample(1.4,4,seen=True,people=[dict(score=.91,box=[20,100,160,390])])
        self.assertTrue(self.a.problem)
        self.assertFalse(self.a.state()["using_last"])

    def test_receipt_refreshes_half_second_but_a_frozen_camera_still_expires(self):
        a=self.a
        self.sample(1.45,3,seen=True,capture=1.21)
        self.sample(1.52,4,capture=1.32)
        self.assertAlmostEqual(a.motion_until,1.95)
        self.sample(1.66,5,seen=True,capture=1.59)
        self.assertAlmostEqual(a.motion_until,2.16)
        self.sample(2.17,5,seen=True,capture=1.59)
        self.assertTrue(a.problem)

    def test_empty_frame_cannot_start_motion(self):
        self.a.release()
        self.sample(1.31,3)
        self.assertFalse(self.a.state()["ready"])
        self.assertFalse(self.a.state()["using_last"])


class ConsoleTests(fixtures.IsolatedConsole):
    def setUp(self):
        self.port = fixtures.VirtualPort()
        self.base = self.virtual_base(lambda *a, **kw: self.port)
        camera, self.vision, self.lamp, lift = (Mock() for _ in range(4))
        obs, cam = project(START, PERSON, 1., 0, pan=0.)
        camera.layout = LAYOUT
        camera.state.return_value = cam[1]
        self.lamp.ready.return_value, self.lamp.limits = True, LIMITS
        lift.state.return_value = dict(ready=True, mm=0, height_referenced=True)
        self.app = self.console(Roomba=self.base, CameraHead=camera, LightHead=self.lamp, Lift=lift, Vision=self.vision)
        self.good = True
        def exposure():
            seq = math.floor(time.monotonic()*12)
            return obs | dict(capture=seq/12, sequence=seq, fresh=self.good)
        self.vision.observation.side_effect = exposure
        self.vision.mode, self.vision.target = "follow", "person"
        fixtures.until(lambda: self.base.snapshot()["online"])
        self.token, self.seq = self.app.claim("pc"), 0

    def act(self, action, **fields):
        self.seq += 1
        return self.command(self.app, self.token, self.seq, action, **fields)

    def lock(self):
        self.assertEqual(self.act("base_mode", mode="arc")[0], 200)
        fixtures.until(lambda: self.app.arc.state()["ready"])
        self.assertEqual(self.act("arc_lock", radius_m=3.), (200, {"ok":True}))
        return self.app.arc.lock_id

    def start_press(self, lock, direction="ccw"):
        press = self.seq+1
        self.assertEqual(self.act("arc_drive", direction=direction, lock_id=lock, press=press, speed=90)[0], 200)
        fixtures.until(lambda: self.port.wheels != (0, 0))
        return press

    def test_detour_preview_lock_guard_and_release(self):
        spec = dict(direction="ccw", length_cm=520, near_cm=240, depth_cm=20,
                    half_width_cm=10, inner_clear_cm=0, outer_clear_cm=90)
        params = dict(radius_m=3., detour=spec)
        self.assertEqual(self.post(self.app, "arc-preview", params, identity=None)[0], 401)
        status, preview = self.post(self.app, "arc-preview", params)
        self.assertEqual((status,preview["side"]), (200,"外侧"))
        self.assertIsNone(self.app.arc)
        self.assertEqual(self.act("base_mode", mode="arc")[0], 200)
        fixtures.until(lambda: self.app.arc.state()["ready"])
        self.assertEqual(self.act("arc_lock", **params)[0],400)
        spec["checked"] = True
        short = spec | dict(length_cm=68.33,near_cm=32)
        self.assertEqual(self.act("arc_lock",radius_m=3.,detour=short)[0],400)
        self.assertIsNone(self.app.arc.lock_id)
        self.assertEqual(self.act("arc_lock", **params)[0],200)
        lock = self.app.arc.lock_id
        self.assertEqual(self.act("arc_drive",lock_id=lock,press=self.seq+1,direction="cw",speed=90)[0],400)
        self.assertEqual(self.port.wheels, (0,0))
        press = self.start_press(lock)
        self.port.values[45] = 32
        fixtures.until(lambda: self.port.wheels==(0,0) and self.app.arc.hold is None,.5)
        self.port.values[45] = 0
        fixtures.until(lambda: not self.base.snapshot().get("arc_guard") and not self.base.zero_pending)
        self.assertEqual(self.port.wheels, (0,0))
        self.assertEqual(self.act("arc_drive",lock_id=lock,press=press,direction="ccw",speed=90)[0],409)
        self.assertEqual(self.app.arc.detour.plan.describe(),preview)
        self.assertEqual(self.act("arc_unlock")[0],200)
        self.assertIsNone(self.app.arc.detour)

    def test_compact_route_stops_before_pivot_with_live_lease(self):
        spec = dict(direction="ccw",length_cm=180,near_cm=30,depth_cm=20,
                    half_width_cm=15,inner_clear_cm=75,outer_clear_cm=0,checked=True,compact=True)
        self.assertEqual(self.act("base_mode", mode="arc")[0],200)
        fixtures.until(lambda: self.app.arc.state()["ready"])
        self.assertEqual(self.act("arc_lock",radius_m=3.,detour=spec)[0],200)
        lock = self.app.arc.lock_id
        press = self.start_press(lock)
        def renew():
            self.app.heartbeat("pc", {"lease":self.token})
            response = self.act("arc_drive",direction="ccw",lock_id=lock,press=press,speed=90)
            self.assertEqual(response[0],200,(response,self.app.arc.state()))
        self.assertTrue(all(w>0 for w in self.port.wheels))
        for i in range(1, 21):
            self.port.values.update({43:46*i,44:46*i})
            # Wait until the arc worker has consumed each odometry update.
            # Batching three accelerated fixture steps trips the 5 cm jump guard.
            fixtures.until(lambda:self.app.arc.estimate <= 3.001 - .0204*i)
            if not i%4: renew()
        fixtures.until(lambda:self.port.wheels==(0,0) and not self.base.zero_pending)
        self.assertEqual(self.app.arc.detour.next_stage,"pass")
        renew()
        time.sleep(.12)
        self.assertEqual(self.port.wheels,(0,0))
        renew()
        fixtures.until(lambda: self.port.wheels[0]*self.port.wheels[1]<0,.5)
        self.assertEqual(self.app.arc.detour.stage,"pass")
        self.port.values[45]=1
        fixtures.until(lambda:self.port.wheels==(0,0) and self.app.arc.hold is None,.5)
        self.assertEqual(self.act("arc_drive",direction="ccw",lock_id=lock,press=press,speed=90)[0],409)

    def test_setup_release_replay_unlock_and_manual_driving(self):
        lock = self.lock()
        self.assertFalse(any(w[0] == 145 and w[1:5] != bytes(4) for w in self.port.events))
        self.lamp.aim.assert_not_called()
        self.assertEqual(self.act("press_clean")[0], 409)
        self.assertEqual(self.act("drive", direction="forward", speed=90)[0], 409)
        self.assertEqual(self.act("arc_lock", radius_m=2.)[0], 400)
        press = self.start_press(lock)
        self.assertEqual(self.act("arc_drive", direction="ccw", lock_id=lock, press=press, speed=90)[0], 200)
        self.assertEqual(self.act("drive_stop")[0], 200)
        self.assertEqual(self.port.wheels, (0, 0))
        self.assertFalse(self.base.snapshot()["zero_pending"])
        self.assertEqual(self.act("arc_drive", direction="ccw", lock_id=lock, press=press, speed=90)[0], 409)
        self.start_press(lock, "cw")
        self.assertEqual(self.act("arc_unlock")[0], 200)
        self.assertEqual(self.port.wheels, (0, 0))
        self.assertIsNone(self.app.arc.lock_id)
        self.assertTrue(self.app.arc.state()["adjusting"])
        self.assertEqual(self.act("arc_drive", direction="ccw", lock_id=lock, press=self.seq+1, speed=90)[0], 409)
        self.assertEqual(self.act("drive", direction="forward", speed=70)[0], 200)
        fixtures.until(lambda: self.port.wheels == (70, 70))
        self.assertEqual(self.act("base_mode", mode="manual")[0], 200)
        self.assertIsNone(self.app.arc)
        self.assertEqual(self.port.wheels, (0, 0))

    def test_oi_near_stop_no_resume_and_independent_lamp(self):
        lock = self.lock()
        self.start_press(lock)
        self.assertEqual(self.act("lamp_sync", mode="arc", lock_id=lock)[0], 200)
        fixtures.until(lambda: self.lamp.aim.called)
        self.port.values[45] = 1  # Extreme side beam, outside the manual forward mask.
        fixtures.until(lambda: self.port.wheels == (0, 0) and self.app.arc.hold is None)
        self.port.values[45] = 0
        fixtures.until(lambda: self.app.outputs["base"].stopping is None and not self.base.snapshot()["arc_guard"])
        self.assertIsNotNone(self.app.lamp_sync)
        self.assertEqual(self.port.wheels, (0, 0))
        press = self.start_press(lock)
        self.good = False
        fixtures.until(lambda: self.app.arc.hold is None and self.port.wheels == (0, 0))
        fixtures.until(lambda: self.app.lamp_sync is None)
        self.good = True
        fixtures.until(lambda: self.app.arc.state()["ready"])
        self.assertEqual(self.act("arc_drive", direction="ccw", lock_id=lock, press=press, speed=90)[0], 409)
        self.assertEqual(self.port.wheels, (0, 0))

    def test_motor_deadline_never_outlives_image_or_operator(self):
        b=self.base
        with self.assertRaisesRegex(ValueError,"过期"):
            b.drive_arc(30,-30,b.odom_epoch,time.monotonic()-1)
        limit=time.monotonic()+.16
        b.drive_arc(30,-30,b.odom_epoch,limit)
        self.assertLessEqual(b.deadline,limit)
        fixtures.until(lambda:self.port.wheels!=(0,0))
        fixtures.until(lambda:self.port.wheels==(0,0),.35)
        self.assertIsNone(b.direction)

    def test_deadman_with_live_lease_and_camera_release(self):
        lock = self.lock()
        press = self.start_press(lock)
        self.app.heartbeat("pc", {"lease":self.token})
        fixtures.until(lambda: self.app.arc.hold is None and self.app.outputs["base"].stopping is None, HOLD_TIME+.4)
        self.assertEqual(self.port.wheels, (0, 0))
        self.assertEqual(self.act("arc_drive", direction="ccw", lock_id=lock, press=press, speed=90)[0], 409)
        self.start_press(lock)
        self.assertEqual(self.act("head_stop", head="camera")[0], 200)
        self.assertEqual(self.port.wheels, (0, 0))
        self.assertFalse(self.app.arc.state()["ready"])

    def test_lost_lease_new_owner_and_old_epoch(self):
        lock = self.lock()
        old_epoch = self.base.odom_epoch-1
        with self.assertRaisesRegex(ValueError, "里程"):
            self.base.drive_arc(50, 60, old_epoch)
        self.start_press(lock)
        self.app.expire(self.app.last_seen+3.)
        self.assertIsNone(self.app.arc)
        self.assertEqual(self.port.wheels, (0, 0))
        self.app.claim("phone")
        self.assertEqual(self.act("arc_drive", direction="ccw", lock_id=lock, press=self.seq+1, speed=90)[0], 409)

    def test_global_stop_from_phone_drops_arc_and_lamp_in_controlling_window(self):
        lock = self.lock()
        self.start_press(lock)
        self.assertEqual(self.act("lamp_sync", mode="arc", lock_id=lock)[0], 200)
        self.assertEqual(self.post(self.app, "stop", {}, identity="phone")[0], 200)
        self.assertEqual(self.port.wheels, (0, 0))
        self.assertIsNone(self.app.lamp_sync)
        self.assertIsNone(self.app.arc)
        self.assertIsNone(self.app.owner)

    def test_unverified_box_stops_pivot_and_cannot_restart_from_old_press(self):
        lock = self.lock()
        press = self.start_press(lock)
        exposure = self.vision.observation.side_effect
        self.vision.observation.side_effect = lambda: exposure() | dict(arc_box_check="unconfirmed")
        fixtures.until(lambda: self.port.wheels == (0,0) and self.app.arc.hold is None)
        self.assertIn("缩小", self.app.arc.note)
        self.vision.observation.side_effect = exposure
        fixtures.until(lambda: self.app.arc.state()["ready"] and not self.base.zero_pending)
        self.assertEqual(self.app.arc.lock_id,lock)
        self.assertEqual(self.port.wheels,(0,0))
        self.assertEqual(self.act("arc_drive", direction="ccw", lock_id=lock, press=press, speed=90)[0],409)

    def hide_on_next_exposure(self):
        original=self.vision.observation.side_effect
        with self.app.lock:
            seq=self.app.arc.last_sequence
            def blank():
                observation=original()
                if observation["sequence"]>seq:
                    observation.update(people=[],arc_box_check="missing")
                return observation
            self.vision.observation.side_effect=blank
        return original

    def test_renewals_do_not_refresh_missing_person_or_restart_a_stopped_press(self):
        lock=self.lock()
        press=self.start_press(lock)
        exposure=self.hide_on_next_exposure()
        cutoff=self.app.arc.motion_until
        fixtures.until(lambda:self.app.arc.state()["using_last"])
        self.assertNotEqual(self.port.wheels,(0,0))
        self.assertEqual(self.act("arc_drive",direction="ccw",lock_id=lock,press=press,speed=90)[0],200)
        self.assertEqual(self.app.arc.motion_until,cutoff)
        self.assertLessEqual(self.base.deadline,cutoff)
        fixtures.until(lambda:self.port.wheels==(0,0) and self.app.arc.hold is None,.8)
        self.assertIn("0.5",self.app.arc.note)
        self.vision.observation.side_effect=exposure
        fixtures.until(lambda:self.app.arc.state()["ready"] and not self.base.zero_pending)
        self.assertEqual(self.act("arc_drive",direction="ccw",lock_id=lock,press=press,speed=90)[0],409)
        self.assertEqual(self.port.wheels,(0,0))

    def test_obstacle_interrupts_a_short_miss_without_waiting_for_timeout(self):
        lock=self.lock()
        self.start_press(lock)
        self.hide_on_next_exposure()
        fixtures.until(lambda:self.app.arc.state()["using_last"])
        self.port.values[45]=1
        fixtures.until(lambda:self.port.wheels==(0,0) and self.app.arc.hold is None,.32)
        self.assertFalse(self.app.arc.state()["using_last"])

    def test_new_detection_keeps_same_press_and_release_stops_during_next_miss(self):
        lock=self.lock()
        press=self.start_press(lock)
        exposure=self.hide_on_next_exposure()
        fixtures.until(lambda:self.app.arc.state()["using_last"])
        first=self.app.arc.motion_until
        end=self.app.arc.miss[1]
        self.vision.observation.side_effect=lambda: (obs if (obs:=exposure())["sequence"]>end else
                                                     obs|dict(people=[],arc_box_check="missing"))
        fixtures.until(lambda:self.app.arc.motion_until>first)
        self.assertFalse(self.app.arc.state()["using_last"])
        self.assertEqual(self.app.arc.hold,press)
        self.assertEqual(self.act("arc_drive",direction="ccw",lock_id=lock,press=press,speed=90)[0],200)
        self.hide_on_next_exposure()
        fixtures.until(lambda:self.app.arc.state()["using_last"])
        self.assertEqual(self.act("drive_stop")[0],200)
        self.assertEqual(self.port.wheels,(0,0))
        self.assertIsNone(self.app.arc.hold)

    def test_arc_safety_flags_include_all_six_beams_side_wall_and_virtual_wall(self):
        blank = dict.fromkeys(range(59), 0)
        for index, value in [(45, 1<<i) for i in range(6)]+[(8, 1), (13, 1), (7, 1), (7, 4),
                                                           (9, 1), (12, 1), (14, 8), (34, 1)]:
            self.assertTrue(obstacle(blank | {index:value}, "arc"))
