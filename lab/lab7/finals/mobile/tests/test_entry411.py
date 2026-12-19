from copy import deepcopy
import unittest
from entry_check import initial,drive_leg
from junction import dock_link

class Entry(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.seed=initial()
    def test_branch_before_search(self):
        n,cmd,x,_=self.seed
        self.assertEqual(x['decision']['sign'],-1)
        self.assertEqual(cmd,(0.,0.))
        self.assertGreater(n.corner_plan['bearing']-n.yaw,0)
        self.assertGreater(n.corner_plan['exit_margin_m'],.018+n.uncertainty)
        self.assertEqual(n.route['legs'][8]['to'],[-.45,3.01])
        for delay in (1,4):
            r=drive_leg(self.seed,delay,.02,1.035)
            self.assertGreater(r['first'][1],0.)
            self.assertTrue(r['success'],r)
    def test_reject_bad_geometry_or_support(self):
        for issue in ('conflict','uncertain','blocked','lost','not dock','far'):
            n=deepcopy(self.seed[0])
            if issue=='conflict': n.conflicts.append((n.time,.2,.2))
            if issue=='uncertain': n.uncertainty=.06
            if issue=='blocked': n.field.clear=lambda x,y:.17 if x<-.10 else .25
            if issue=='lost': n.last_support=0.
            if issue=='not dock': n.route['legs'][8].pop('dock')
            if issue=='far': n.y-=.20
            self.assertIsNone(dock_link(n),issue)
    def test_contact_and_blockage(self):
        n,_,x,_=deepcopy(self.seed)
        self.assertEqual(n.tick(n.time+.05,x['odom'],x['ir'],x['flags'],contact=True),(0.,0.))
        self.assertEqual(n.reason,'physical bumper')
        r=drive_leg(self.seed,2,.02,1.,blocked=True)
        self.assertGreater(r['min_gap_m'],0.)
        self.assertEqual(r['state'],'replan')
        self.assertFalse(r['success'])

