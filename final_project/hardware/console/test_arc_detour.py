"""Closed loop tests. Only synthetic images, odometry and wheel feedback."""
import math
import unittest

import test_manual_arc as motion
from arc_detour import Detour, plan_detour
from recording import telemetry


ROUTE = dict(length_cm=520, near_cm=240, depth_cm=20, half_width_cm=10,
             inner_clear_cm=85, outer_clear_cm=105, direction="ccw", checked=True)
TIGHT = ROUTE | dict(compact=True, length_cm=180, near_cm=30, half_width_cm=15,
                     inner_clear_cm=75, outer_clear_cm=0)


def simulate(spec, radius=2.5, pause=True):
    person = (radius, 0., .1)
    arc = motion.ManualArc()
    for i in range(3):
        base = motion.observe(arc, motion.START, person, 1. + i*.1, i)
    arc.lock(radius, 10, base, 1.2, spec)
    x, y, yaw = motion.START
    dt = .1
    arc.hold = 11
    route = arc.detour
    trace = []
    for i in range(2600):
        now = 1.3 + i*dt
        pose = x, y, yaw
        pan = None
        if route.plan.compact:
            bearing = math.atan2(-y, radius-x) - yaw
            pan = min(90.,max(-90.,math.degrees(math.atan2(math.sin(bearing),math.cos(bearing)))))
        obs, camera = motion.project(pose, person, now, 3+i, pan=pan)
        base = motion.base_sample(pose, now, encoders=[0, 0] if route.braking or route.next_stage else None)
        arc.update(base, camera, obs, motion.LAYOUT, 0., now, 0.)
        if arc.problem:
            raise AssertionError((arc.problem, route.state(), (x, y, yaw)))
        if pause and route.s >= route.plan.near:
            arc.release()
            arc.hold, arc.aligning, pause = 12, True, False
        if route.finished:
            return arc, trace
        if route.braking:
            continue
        try:
            left, right = arc.wheels(spec["direction"], 150)
        except ValueError:
            if not route.braking:
                raise
            arc.release()
            continue
        trace.append(dict(t=round(i*dt, 2), x=x, y=y, yaw=yaw, s=route.s, phase=route.phase,
                          radius=math.hypot(x-radius, y), target=route.target, left=left, right=right))
        delta = (right-left)/motion.WHEEL_SPAN_MM * dt
        travel = (left+right)/2000 * dt
        x += travel*math.cos(yaw+delta/2)
        y += travel*math.sin(yaw+delta/2)
        yaw += delta
    raise AssertionError(("route did not finish", route.state()))


class RouteTests(unittest.TestCase):
    def test_compact_uses_highest_box_for_lock_and_drive_in_either_order(self):
        arc = motion.ManualArc()
        for seq in range(6):
            now = 1. + seq*.15
            obs, cam = motion.project(motion.START, (2.30, 0., .1), now, seq)
            main = obs["people"][0] | dict(score=.790)
            other = dict(score=.556, box=[110, 220, 173, 445], pitch_anchor_y=300)
            obs.update(selection="highest", arc_box_check="multiple",
                       people=[main, other] if seq % 2 else [other, main])
            base = motion.base_sample(motion.START, now)
            arc.update(base, cam, obs, motion.LAYOUT, 0., now, 0.)
            self.assertFalse(arc.problem)
            self.assertEqual(tuple(arc.sights[-1].box), tuple(main["box"]))
            if seq == 2:
                arc.lock(2.30, 10, base, now, TIGHT)
                arc.hold = 11
            if seq >= 3:
                self.assertTrue(all(0 < w <= 40 for w in arc.wheels("ccw", 40)))
        obs["people"][1]["score"] = main["score"]
        obs.update(capture=2., sequence=6)
        arc.update(motion.base_sample(motion.START, 2.), (2., cam[1]), obs, motion.LAYOUT, 0., 2., 0.)
        self.assertIn("并列", arc.problem)

    def test_tight_entry_real_radius_and_both_turn_directions(self):
        for direction in ("cw","ccw"):
            for near in (30, 58):
                with self.subTest(direction=direction,near=near):
                    spec = TIGHT | dict(direction=direction,near_cm=near,length_cm=near+150)
                    arc,trace = simulate(spec, 2.3)
                    p = arc.detour.plan
                    self.assertTrue(arc.detour.finished and arc.detour.rejoined)
                    self.assertGreaterEqual(min(p.obstacle_distance(r["s"],r["radius"]) for r in trace),.23)
                    self.assertTrue(all(0 <= r["left"]+r["right"] <= 80 for r in trace))
                    self.assertLessEqual(max(max(abs(r["left"]),abs(r["right"])) for r in trace),40)
                    self.assertIn("朝圆心短移", {r["phase"] for r in trace})
                    self.assertGreaterEqual(sum(r["left"]==r["right"]==0 for r in trace),9)
                    sign = 1 if direction=="ccw" else -1
                    goal = (2.3-2.3*math.cos(p.length/2.3),-sign*2.3*math.sin(p.length/2.3))
                    self.assertLess(math.dist(arc.pose[:2],goal),.03)

    def test_tight_clearance_and_no_implicit_fallback(self):
        for bad in (dict(near_cm=25),dict(inner_clear_cm=50),dict(length_cm=142),dict(compact=1),
                    dict(compact=False),dict(inner_clear_cm=0,outer_clear_cm=150)):
            with self.assertRaises(ValueError):
                plan_detour(2.3,TIGHT|bad)
        with self.assertRaisesRegex(ValueError,"过近"):
            plan_detour(1.6,TIGHT)

    def test_tight_turn_inhibit_and_timeout(self):
        route = Detour(plan_detour(2.3,TIGHT))
        for i in range(1,11):
            route.update(0,2.3-.041*i,0.,dict(odom_stamp=i/10))
        self.assertEqual(route.next_stage,"pass")
        self.assertEqual(route.steering("ccw",1.89,0.,90)[1],0)
        with self.assertRaisesRegex(ValueError,"未确认停稳"):
            route.update(0,1.89,0.,dict(odom_stamp=2.6))
        with self.assertRaises(ValueError):
            route.steering("ccw",1.89,0.,90)

    def test_measured_short_arc_cannot_fit_even_with_open_sides(self):
        # Original 68.33 cm, estimated 15 cm bumper gap plus about 17 cm to axle.
        with self.assertRaisesRegex(ValueError, "原终点离障碍太近"):
            plan_detour(2.5, ROUTE | dict(length_cm=68.33, near_cm=32))
        with self.assertRaisesRegex(ValueError, "前至少"):
            plan_detour(2.5, ROUTE | dict(near_cm=40))
        with self.assertRaisesRegex(ValueError, "净空"):
            plan_detour(2.5, ROUTE | dict(inner_clear_cm=0, outer_clear_cm=60))

    def test_invalid_input_cannot_enable_motion(self):
        for key, value in (("direction", "auto"), ("length_cm", 900), ("near_cm", False),
                           ("depth_cm", float("nan")), ("half_width_cm", 0),
                           ("inner_clear_cm", -1), ("outer_clear_cm", float("inf"))):
            with self.subTest(key=key), self.assertRaises(ValueError):
                plan_detour(2.5, ROUTE | {key:value})
        arc = motion.ManualArc()
        for i in range(3):
            base = motion.observe(arc, motion.START, motion.PERSON, 1. + i*.1, i)
        with self.assertRaisesRegex(ValueError, "净空"):
            arc.lock(3, 12, base, 1.2, ROUTE | dict(checked=1))
        self.assertIsNone(arc.center)
        self.assertIsNone(arc.detour)

    def test_controller_rejoins_same_orbit_in_both_directions_and_stops(self):
        for direction in ("cw", "ccw"):
            for outer in (0, 105):
                with self.subTest(direction=direction, outer=outer):
                    arc, trace = simulate(ROUTE | dict(direction=direction, outer_clear_cm=outer))
                    p = arc.detour.plan
                    self.assertEqual(p.offset > 0, bool(outer))
                    self.assertLess(max(abs(r["radius"]-r["target"]) for r in trace), .03)
                    self.assertLessEqual(max(max(abs(r["left"]),abs(r["right"])) for r in trace), 50)
                    self.assertTrue(all(abs(r["radius"]-2.5) > .35 for r in trace if 2.4 <= r["s"] <= 2.6))
                    sign = 1 if direction=="ccw" else -1
                    end = (2.5-2.5*math.cos(5.2/2.5), -sign*2.5*math.sin(5.2/2.5))
                    self.assertLess(math.dist(arc.pose[:2],end), .03)
                    self.assertTrue(arc.detour.rejoined and arc.detour.finished)
                    self.assertEqual([*dict.fromkeys(r["phase"] for r in trace)],
                                     ["沿原弧","驶离原弧","绕过障碍","并回原弧","回到原弧"])
                    with self.assertRaisesRegex(ValueError, "终点"):
                        arc.wheels(direction,75)
                    row = telemetry({"arc":arc.state()})
                    self.assertEqual(row["detour_finished"], 1)
                    self.assertEqual(row["detour_length_cm"],520)

    def test_early_and_wrong_way_restarts_and_path_departure(self):
        route = Detour(plan_detour(2.5, ROUTE))
        with self.assertRaisesRegex(ValueError,"方向"):
            route.steering("cw", 2.5, math.pi/2, 50)
        for step, radius in ((.07, 2.5), (-.03, 2.5), (.01, 2.56)):
            route = Detour(plan_detour(2.5, ROUTE))
            with self.assertRaises(ValueError):
                route.update(math.degrees(step/2.5), radius, math.pi/2, {})
            self.assertTrue(route.state()["blocked"])
            with self.assertRaises(ValueError):
                route.steering("ccw",2.5,math.pi/2,50)

    def test_cannot_finish_at_wrong_heading_or_without_stop_ack(self):
        p = plan_detour(2.5, ROUTE)
        route = Detour(p)
        route.s = 5.08
        with self.assertRaisesRegex(ValueError,"未能"):
            route.update(math.degrees(5.11/2.5), 2.5, 0., {})
        route = Detour(p)
        route.s, route.rejoined = 5.19, True
        with self.assertRaisesRegex(ValueError,"停车确认"):
            route.steering("ccw",2.5,math.pi/2,50)
        for t, pending, left, finished in ((1.,True,0,False), (1.4,False,0,False),
                                           (1.7,False,1,False), (1.7,False,1,False),
                                           (2.,False,1,True)):
            route.update(math.degrees(5.19/2.5), 2.5, math.pi/2,
                         {"zero_pending":pending,"requested_wheels":[0,0],
                          "odom_stamp":t,"encoders":[left,0]})
            self.assertEqual(route.finished, finished)
        with self.assertRaisesRegex(ValueError,"超出"):
            route.update(math.degrees(5.23/2.5), 2.5, math.pi/2, {})
        self.assertFalse(route.finished)
