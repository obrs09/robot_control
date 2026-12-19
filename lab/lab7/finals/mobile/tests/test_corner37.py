"""V3.6 return to Tag 1. Same braking command, different successor state."""
from copy import deepcopy
import unittest
from corner_check import initial,drive_leg

class Junction(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.seed=initial()

    def test_brake_not_abort(self):
        n,cmd,x,_=self.seed
        self.assertEqual(x['state'],'fault')
        self.assertEqual(n.state,'settle')
        self.assertEqual(cmd,(0.,0.))
        self.assertAlmostEqual(n.errors()[0],.00758246,places=6)
        self.assertLess(abs(n.corner_plan['remaining_m']-n.corner_plan['coast_m']),.005)
        self.assertLess(n.corner_plan['turn_rad'],0.)
        self.assertEqual(n.i,5)

    def test_no_route_shortcut(self):
        for fault in ('blocked exit','earlier','lost','detour','conflict','finish','dock','unverified'):
            n=deepcopy(self.seed[0])
            if fault=='blocked exit':n.field.clear=lambda x,y:.17
            if fault=='earlier':n.shift(-.08,0.)
            if fault=='lost':n.uncertainty=.09
            if fault=='detour':n.detour=(.58,3.,.059)
            if fault=='conflict':n.conflicts.append((1.,1.,1.))
            if fault=='finish':n.leg['finish']=True
            if fault=='dock':n.leg['dock']='B'
            if fault=='unverified':n.leg_fixes=0
            if fault=='detour':self.assertIsNotNone(n.corner_exit())
            else:self.assertIsNone(n.corner_exit(),fault)
        n=deepcopy(self.seed[0])
        self.assertFalse(n.plan_corner([0,70,62,20,10,160],self.seed[2]['flags'],.0076,-.148,1.85,2.76,.043))

    def test_braking_and_contact(self):
        for kind in ('drift','bumper','raw'):
            n,_,q,_=deepcopy(self.seed)
            od=q['odom'][:]
            raw=q['ir'][:]
            if kind=='drift':od[0]+=.021
            if kind=='raw':raw[2]=900
            self.assertEqual(n.tick(n.time+.05,od,raw,contact=kind=='bumper'),(0.,0.))
            self.assertEqual(n.state,'settle' if kind=='raw' else 'fault',kind)
            self.assertEqual(n.i,5)

    def test_pivot_and_new_tag(self):
        for gain in (1.,1.05):
            r=drive_leg(self.seed,3,.04,gain)
            self.assertTrue(r['success'],r)
        r=drive_leg(self.seed,3,.04,1.,blind=True)
        self.assertEqual(r['reason'],'junction exit tag not confirmed')
        self.assertFalse(r['success'])
        self.assertEqual(r['fixes'],0)

