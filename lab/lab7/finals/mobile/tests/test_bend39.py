"""Checks for the A-return pivot and an actual blocked branch."""
from copy import deepcopy
import math
import unittest
from corner_check import initial,drive_leg

class ReturnBend(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.seed=initial('bend38')

    def test_only_old_failure_changes(self):
        n,cmd,x,_=self.seed
        self.assertAlmostEqual(n.time,223.850447744)
        self.assertEqual((x['state'],n.state,cmd),('fault','settle',(0.,0.)))
        self.assertEqual(x['flags'],[False,True,True,False,False,False])
        self.assertIsNone(n.corner_exit())
        self.assertTrue(n.corner_plan['merge'] and n.corner_plan['inspect_exit'])
        self.assertLess(n.corner_plan['turn_rad'],0.)
        self.assertLess(math.hypot(*n.errors()[:2]),.018)
        self.assertLess(math.dist(n.pose,x['pose']),1.e-7)

    def test_reject_ineligible_exits(self):
        for fault in ('lost','unverified','straight','blocked','turn away','early','dock','finish','conflict'):
            n=deepcopy(self.seed[0])
            nxt=n.route['legs'][n.i+1]
            if fault=='lost':n.uncertainty=.05
            if fault=='unverified':nxt.pop('tag')
            if fault=='straight':nxt['angle']=n.angle
            if fault=='blocked':n.field.clear=lambda x,y:.175
            if fault=='turn away':n.yaw=n.angle+.17
            if fault=='early':n.shift(-.02,0.)
            if fault=='dock':nxt['dock']='B'
            if fault=='finish':nxt['finish']=True
            if fault=='conflict':n.conflicts.append((n.time,.5,.5))
            self.assertIsNone(n.corner_exit(merge=True),fault)
            self.assertEqual(n.arrived(),(0.,0.))
            self.assertEqual(n.state,'replan',fault)

    def test_side_and_bumper(self):
        n,_,q,_=deepcopy(self.seed)
        self.assertTrue(n.plan_corner([15,68,58,22,10,120],q['flags'],.012,-.168,1.8,2.,.028,
                                       allow_inspection=True,merge=True))
        self.assertEqual(n.tick(n.time+.05,q['odom'],q['ir'],contact=True),(0.,0.))
        self.assertEqual(n.reason,'physical bumper')

    def test_requires_tag_and_new_view(self):
        for guard,reason in [('blind','junction exit tag not confirmed'),('blocked','outside tracking envelope')]:
            r=drive_leg(self.seed,2,.02,1.,**{guard:True})
            self.assertEqual((r['reason'],r['state'],r['success']),(reason,'replan',False))
            self.assertGreater(r['min_gap_m'],0.)
        for k in (1,4):
            r=drive_leg(self.seed,k,.04,1.05,distance=.32)
            self.assertTrue(r['success'],r)

