from unittest import TestCase
from copy import deepcopy
from math import dist
import station
from return428 import recorded,ss,sample

class ExitFromB(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.seed=recorded()

    def test_clearance_by_wall(self):
        n,cmd,i=deepcopy(self.seed)
        self.assertEqual(i+1,5622)
        self.assertEqual(ss[i]['state'],'look_brake')
        self.assertGreater(cmd[0],0.)
        self.assertIsNone(n.wanted_tag())
        ok,d=station.retrace(n)
        self.assertTrue(ok)
        c=d['corridor']
        self.assertAlmostEqual(c['isotropic_margin_m'],-.00599623,places=6)
        self.assertGreater(c['min_margin_m'],.018)
        n.filter.P[0][0]=.001
        self.assertFalse(station.retrace(n)[0])

    def test_braking_distinct_from_pivot(self):
        n,cmd,i=deepcopy(self.seed)
        _,detail=station.retrace(n)
        cmd=station.recover_return(n,detail)
        self.assertEqual(n.state,'look_brake')
        for q in ss[i+1:]:
            cmd=sample(n,q,cmd)
        self.assertEqual(n.state,'look_turn')
        self.assertAlmostEqual(n.return_view['brake_m'],.01070132,places=6)
        self.assertAlmostEqual(n.decision['drift_m'],.00829,delta=.00005)

    def test_view_timeout_returns_to_leg_without_fix(self):
        n,cmd,i=deepcopy(self.seed)
        before=n.used
        _,detail=station.retrace(n)
        station.recover_return(n,detail)
        n.state='look_fix'
        n.enter=n.time-9.
        od=(*n.prev,0.,0.)
        self.assertEqual(station.observe_return(n,None,od,0.,0.),(0.,0.))
        self.assertEqual(n.state,'look_review')
        n.time+=.5
        self.assertEqual(station.observe_return(n,None,od,0.,0.),(0.,0.))
        self.assertEqual((n.i,n.state,n.return_view,n.used),(9,'turn',None,before))

