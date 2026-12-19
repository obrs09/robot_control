from copy import deepcopy
from math import dist
from unittest import TestCase
from unittest.mock import patch
from return422 import incident, branch
import station


class ReturnFromA(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.seed=incident()

    def test_departure_distance_separated_once(self):
        n,cmd,i,rows=deepcopy(self.seed)
        p=n.return_pivot
        self.assertEqual(rows[i]['cmd'],[0.,0.])
        self.assertEqual(rows[i]['state'],'replan')
        self.assertGreater(cmd[0],0.)
        self.assertAlmostEqual(p['pivot_m'],.015947818,places=7)
        self.assertGreater(n.path_s-p['start_m']-dist(p['departure'][:2],n.pose[:2]),.015)
        ok,d=station.retrace(n)
        self.assertTrue(ok)
        self.assertAlmostEqual(d['travel_m']-d['chord_m'],.000629715,places=7)
        self.assertFalse(station.finish_pivot(n))
        self.assertGreater(n.path_s-n.last_support,1.15)
        n.path_s+=.015
        self.assertFalse(station.retrace(n)[0])

    def test_corridor_checks_and_next_tag(self):
        captured=[]
        orig=station.retrace
        def watch(n):
            ok,d=orig(n)
            if ok and not captured and 'straight_budget_m' in d:
                captured.append(deepcopy(n))
            return ok,d
        with patch.object(station,'retrace',watch):
            self.assertTrue(branch(self.seed,19)['success'])
        n=captured[0]
        self.assertGreater(n.uncertainty,.06)
        for bad in ('lateral','heading','contact','covariance','odometry','prior'):
            b=deepcopy(n)
            if bad=='lateral':b.y+=.08
            if bad=='heading':b.yaw+=.25
            if bad=='contact':b.touch_count+=1
            if bad=='covariance':b.filter.P[1][1]=.01
            if bad=='odometry':b.prev=(b.prev[0]+1.,*b.prev[1:])
            if bad=='prior':b.return_pivot['uncertainty']=.06
            self.assertFalse(orig(b)[0],bad)
        self.assertIsNone(branch(self.seed,19,blind=True)['first'])
        self.assertTrue(branch(self.seed,19,blind=True,restore=True)['success'])

