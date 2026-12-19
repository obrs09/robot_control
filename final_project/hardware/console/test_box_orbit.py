"""Isolated tests for the measured stationary-box course."""
import cmath
import math
import time
from unittest.mock import Mock

import test_controls as fx
from box_orbit import scenario, simulate, Trial, balance_pivot, look_at_center


class OrbitTests(fx.IsolatedConsole):
    def test_edge_whole_course_from_rest(self):
        for gains in ((1,1),(1.6,1.6),(1.55,1.45),(1.35,1.55),(1,1.18),(1.9,1.6),
                      (2.1,2.1),(1.6,1.9),(1.3,1),(1,1.3)):
            a=scenario("edge")
            tr=simulate(a,0j,90,.08,gains)
            self.assertEqual(tr[0][-2:],(32,-32))
            self.assertEqual(list(dict.fromkeys(z[6] for z in tr)),
                             ["切向靠近","沿盒边绕过","向原弧并回","对齐原弧","回到原弧","终点制动"])
            self.assertTrue(a.done and a.rejoined)
            self.assertGreaterEqual(a.closest,.20)
            self.assertLess(a.closest,.225)
            self.assertLess(max(r[5] for r in tr),.30)
            self.assertLess(abs(complex(tr[-1][1],tr[-1][2])-a.point(1.10,0)),.025)

    def test_edge_rejects_old_start_and_detects_drift(self):
        from run_box_orbit import run
        b=dict(online=True,odom_epoch=2,encoders=[1,2],odom_mm=[0,0],heading_deg=0,
               direction=None,requested_wheels=[0,0],mode=1,passive_mode=1)
        msg=dict(seq=1,checked=True,encoders=b["encoders"],epoch=2,survey=[0,0,90],
                 course="edge",track_person=True)
        trial=Trial(b,msg,0)
        self.assertTrue(trial.track_person and trial.tight)
        for bad in (dict(track_person=False),dict(survey=[217,-385,3.2]),dict(outer_rest=True),
                    dict(checkpoint=[1,2]),dict(edge_gap_cm=28),dict(rejoined=True)):
            with self.assertRaises(ValueError):
                Trial(b,msg|bad,0)
        with self.assertRaises(ValueError): run(None,None,None,"edge",edge_gap=28)
        with self.assertRaisesRegex(ValueError,"保护界限"):
            trial.route.observe(trial.route.corner-0.199j*trial.route.edge)
        with self.assertRaisesRegex(ValueError,"偏离贴边"):
            trial.route.observe(complex(.07,.015))

    def test_recent_measured_edge_and_original_goal(self):
        from box_orbit import MeasuredEdge
        p=complex(.217250199,-.38483332)
        for gains in ((1,1),(1.6,1.6),(1.55,1.45),(1.35,1.55),(1,1.18),(1.9,1.6),(2.1,2.1)):
            a=MeasuredEdge(p,3.2,28)
            self.assertAlmostEqual(a.edge_gap(p)-.18,.28)
            tr=simulate(a,p,3.2,.08,gains)
            self.assertGreaterEqual(a.closest,.20)
            self.assertLess(a.closest,.22)
            self.assertIn("沿实测盒边",[z[6] for z in tr])
            self.assertTrue(a.done and a.rejoined)
            self.assertAlmostEqual(a.progress,1.1,delta=.018)
        for gap in (None,2,25,35):
            with self.assertRaises(ValueError): MeasuredEdge(p,3.2,gap)
        with self.assertRaises(ValueError): MeasuredEdge(0j,90,28)

    def test_recorded_delayed_frame_brakes_until_stationary_and_new_exposure(self):
        b=dict(online=True,age_ms=31,odom_epoch=2,encoders=[66,65473],odom_mm=[0,0],heading_deg=0,
               direction=None,requested_wheels=[0,0],mode=2,passive_mode=2,zero_pending=False,
               stop_unconfirmed=False,guard="",arc_guard="",bump=0,near=0,wall=0,charger=0,
               virtual_wall=0,cliff=[0]*4,overcurrent=0,near_signals=[5,24,56,22,45,0],sent_wheels=[0,0])
        msg=dict(seq=1,run=1,checked=True,encoders=b["encoders"],epoch=2,survey=[0.,4.,22.1],
                 course="tight",track_person=True,checkpoint=b["encoders"],turn_only=True)
        trial=Trial(b,msg,0)
        self.assertEqual(trial.update(b,msg,.08,414),(32,-32))
        self.assertEqual(trial.update(b|dict(direction="arc"),msg,.16,714),(0,0))
        self.assertTrue(trial.state()["detour"]["brake"])
        self.assertEqual(trial.update(b|dict(zero_pending=True),msg,.25,867),(0,0))
        self.assertEqual(trial.update(b,msg,.34,433),(0,0))
        b["last_zero_ack_s"]=.31
        for t,age in ((.42,410),(.51,500),(.60,490),(.69,551)):
            self.assertEqual(trial.update(b,msg,t,age),(0,0))
        for bad in (dict(bump=1),dict(near=1),dict(odom_epoch=3),dict(age_ms=200)):
            with self.assertRaises(ValueError): trial.update(b|bad,msg,.75,336)
        with self.assertRaises(ValueError): trial.update(b,msg,.76,1400)
        self.assertEqual(trial.update(b,msg,.79,336),(32,-32))
        self.assertFalse(trial.state()["detour"]["brake"])
        self.assertEqual(trial.route.leg,0)
        with self.assertRaises(ValueError):
            trial.update(b,msg,.87,340)

    def test_tight_limits_and_camera(self):
        plan = scenario("tight")
        self.assertAlmostEqual(plan.requested_offset,.35)
        self.assertAlmostEqual(plan.offset,.4)
        with self.assertRaisesRegex(ValueError,"clearance"):
            plan.observe(plan.point(.45,plan.requested_offset))
        for gains in ((1,1),(1.55,1.45),(1.35,1.55),(1.9,1.6),(2.1,2.1)):
            a=scenario("tight")
            tr=simulate(a,0j,90,.08,gains)
            self.assertTrue(a.rejoined and a.done)
            self.assertGreater(a.closest,.23)
            pans=[look_at_center(a.c,complex(z[1],z[2]),z[3]) for z in tr]
            self.assertLess(abs(pans[0]),1)
            self.assertTrue(all(-90<=x<=90 for x in pans))
            self.assertLess(max(abs(v-u) for u,v in zip(pans,pans[1:])),5)
            self.assertAlmostEqual(pans[-1],90,delta=4)
    def test_recorded_terminal_stall(self):
        p = complex(.99430038,.22618972)
        a = scenario("short")
        for bad,yaw in [(0j,90),(p,65),(p-.05j,27.4)]:
            with self.assertRaises(ValueError): a.restore_rejoin(bad,yaw)
        a.restore_rejoin(p,27.4)
        tr = simulate(a,p,27.4)
        self.assertTrue(a.rejoined and a.done)
        self.assertTrue(all(max(z[-2:])==32 and min(z[-2:])>0 for z in tr[:-1]))
        self.assertTrue(all(.999<z[4]<1.11 for z in tr))

    def test_pivot_balance_after_real_turn(self):
        self.assertEqual(balance_pivot((32,-32),(2,3),(554,65123)),(22,-32))
        self.assertEqual(balance_pivot((-32,32),(3,2),(65123,554)),(-32,22))
        self.assertEqual(balance_pivot((29,-29),(2,3),(32,65509)),(29,-29))
        for ratio in (1.0,1.17,1.33,1.46):
            l=r=0.
            initial=(554,65123)
            while l-r<310:
                counts=[(a+round(b/.4445))%65536 for a,b in zip(initial,(l,r))]
                wl,wr=balance_pivot((32,-32),initial,counts)
                l+=wl*ratio*.08
                r+=wr*.08
                self.assertLess(abs(l+r)/2,6)
        route=scenario("short")
        simulate(route,complex(.023,.013),-14.9)
        self.assertTrue(route.done and route.rejoined)
        self.assertGreater(route.closest,.23)

    def test_continuous_return(self):
        for gains in ((1,1),(1.6,1.6),(1.55,1.45),(1.35,1.55),(1,1.18)):
            a = scenario()
            trace = simulate(a,complex(.044,-.420),-85,.1,gains)
            self.assertTrue(a.rejoined and a.done)
            self.assertGreater(a.closest,.27)
            self.assertLess(abs(a.error),.02)
            self.assertLess(abs(a.progress-a.end),.025)
            self.assertTrue(all(0<max(abs(z[-2]),abs(z[-1]))<=32 for z in trace[:-1]))
            self.assertEqual(trace[-1][-2:],(0,0))

    def test_out_of_bounds(self):
        for p in (complex(.35,-.07),complex(.4,-.9),complex(-.2,0)):
            with self.assertRaises(ValueError):
                scenario().observe(p)

    def test_complete_short_run(self):
        for gains in ((1,1),(1.6,1.6),(1.55,1.45),(1.35,1.55),(1,1.18),(1.9,1.6),(2.1,2.1)):
            a = scenario("short")
            trace = simulate(a,0j,90,.08,gains)
            self.assertEqual(trace[0][-2:],(32,-32))
            self.assertEqual(list(dict.fromkeys(z[6] for z in trace)),
                             ["向外避让","沿外弧绕过","向原弧并回","对齐原弧","回到原弧","终点制动"])
            self.assertTrue(a.rejoined and a.done)
            self.assertGreater(a.closest,.23)
            self.assertLess(abs(a.error),.02)
            self.assertLess(abs(a.progress-1.1),.018)
            self.assertTrue(all(0<max(abs(z[-2]),abs(z[-1]))<=32 for z in trace[:-1]))

    def test_brake_requires_fresh_ack_and_stable_encoders(self):
        b = dict(online=True,age_ms=18,odom_epoch=2,encoders=[2814,4078],odom_mm=[-563,1237],
                 heading_deg=136.8,direction=None,requested_wheels=[0,0],mode=2,passive_mode=2,
                 zero_pending=False,stop_unconfirmed=False,guard="",arc_guard="",bump=0,near=0,
                 wall=0,charger=0,virtual_wall=0,cliff=[0]*4,overcurrent=0,near_signals=[8,24,60,14,36,0])
        msg = dict(seq=1,run=1,checked=True,encoders=b["encoders"],epoch=2,survey=[0,0,90],course="short")
        with self.assertRaises(ValueError):
            Trial(b,msg|dict(survey=[44,-420,-85]),0)
        trial = Trial(b,msg,0)
        p, yaw = complex(*b["odom_mm"]), b["heading_deg"]
        for i in range(1450):
            t = .08*i
            left,right = trial.update(b,msg,t)
            if trial.route.done: break
            angle = math.degrees((right-left)*.08/235)
            p += cmath.rect((right+left)*.04,math.radians(yaw+angle/2))
            yaw += angle
            b.update(direction="arc",odom_mm=[round(p.real),round(p.imag)],heading_deg=(yaw+180)%360-180,
                     requested_wheels=[left,right])
        self.assertTrue(trial.route.done)
        self.assertFalse(trial.finished)
        b.update(direction=None,requested_wheels=[0,0],sent_wheels=[0,0],last_zero_ack_s=t-1)
        for i in range(1,7):
            self.assertEqual(trial.update(b,msg,t+i*.1),(0,0))
        self.assertFalse(trial.finished)
        b["last_zero_ack_s"] = t+.7
        trial.update(b,msg,t+.72)
        b["encoders"] = [3000,5000]
        for i in range(8,13):
            self.assertEqual(trial.update(b,msg,t+i*.1),(0,0))
        self.assertFalse(trial.finished)
        trial.update(b,msg,t+1.3)
        self.assertTrue(trial.state()["detour"]["finished"])
        with self.assertRaises(ValueError):
            trial.update(b,msg,t+1.4)

    def test_actual_client_loop(self):
        b=dict(online=True,age_ms=50,odom_epoch=1,encoders=[0,0],odom_mm=[0,0],heading_deg=0,
               direction=None,requested_wheels=[0,0],mode=2,passive_mode=2,zero_pending=False,
               stop_unconfirmed=False,guard="",arc_guard="",bump=0,near=0,wall=0,charger=0,
               virtual_wall=0,cliff=[0]*4,overcurrent=0,near_signals=[14]*6)
        msg=dict(seq=1,run=1,checked=True,encoders=[0,0],epoch=1,survey=[44,-420,-85])
        trial=Trial(b,msg,0)
        p=0j; yaw=0
        for i in range(1420):
            t=.08*i
            left,right=trial.update(b,msg,t)
            if trial.route.done: break
            dt=.08
            angle=math.degrees((right-left)*dt/235)
            p+=cmath.rect((right+left)*dt/2,math.radians(yaw+angle/2))
            yaw+=angle
            b.update(direction="arc",odom_mm=[round(p.real),round(p.imag)],heading_deg=round(yaw,1),requested_wheels=[left,right])
        self.assertTrue(trial.route.rejoined and trial.route.done)
        self.assertEqual((left,right),(0,0))
        b.update(direction=None,requested_wheels=[0,0])
        for bad in (dict(near=1),dict(bump=3),dict(odom_epoch=2),dict(age_ms=201),dict(arc_guard="near"),dict(cliff=[1,0,0,0])):
            trial=Trial(b,msg,0)
            with self.assertRaises(ValueError):
                trial.update(b|bad,msg,.1)
        with self.assertRaises(ValueError):
            Trial(b,msg,0).update(b,msg,.4)

    def test_stop_cancels_trial(self):
        port=fx.VirtualPort()
        base=self.virtual_base(lambda *a,**kw:port)
        cam,light,lift=Mock(),Mock(),Mock()
        cam.state.return_value=light.state.return_value={"enabled":[False,False]}
        lift.state.return_value=dict(direction=0)
        app=self.console(Roomba=base,CameraHead=cam,LightHead=light,Lift=lift)
        app.vision.mode="live";app.vision.state.return_value={"live":True}
        app.recorder.status=Mock(return_value={"id":"test","active":True})
        fx.until(lambda:base.snapshot()["online"])
        token=app.claim("test")
        def call(seq,action,**args):
            app.act("test",dict(lease=token,seq=seq,action=action,stamp=time.monotonic(),recording="test",**args))
        b=base.snapshot()
        call(1,"orbit_prepare",checked=True,epoch=b["odom_epoch"],encoders=b["encoders"],survey=[44,-420,-85])
        self.assertEqual(port.wheels,(0,0))
        call(2,"orbit_tick",run=1,encoders=b["encoders"])
        fx.until(lambda: port.wheels!=(0,0))
        call(3,"drive_stop")
        fx.until(lambda:port.wheels==(0,0))
        with self.assertRaises(ValueError):call(4,"orbit_tick",run=1)
        self.assertEqual(port.wheels,(0,0))
