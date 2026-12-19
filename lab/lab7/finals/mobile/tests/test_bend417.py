from copy import deepcopy
from unittest import TestCase
from unittest.mock import patch
from bend417 import incident,step,ClosingWall
from field import setup,resolve_start,ROOT


class Handoff(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows,cls.seed=incident()

    def test_same_prefix_preserves_first_turn(self):
        n=deepcopy(self.seed)
        q=self.rows[1397]
        self.assertEqual(q['cmd'],[.026,.38])
        with patch.object(ClosingWall,'approach',lambda *args:None):
            self.assertEqual(step(deepcopy(n),q),tuple(q['cmd']))
        v,w=step(n,q)
        self.assertGreater(v,0.)
        self.assertLess(w,0.)
        self.assertEqual(n.mode,'bend_approach')
        self.assertEqual(n.i,1)
        self.assertLess(n.decision['requested_shift_m'],.002)
        self.assertGreater(n.decision['target_rad'],0.)
        self.assertAlmostEqual(n.x,q['pose'][0])
        self.assertAlmostEqual(n.y,q['pose'][1])

    def test_urgent_obstacle_preempts(self):
        for j in (0,1,2,3,4):
            n=deepcopy(self.seed)
            q=deepcopy(self.rows[1397])
            q['flags'][j]=True
            step(n,q)
            self.assertNotEqual(n.mode,'bend_approach')
        n=deepcopy(self.seed)
        q=self.rows[1397]
        self.assertEqual(n.tick(q['control_s'],q['odom'],q['ir'],contact=True),(0.,0.))
        self.assertEqual(n.reason,'physical bumper')

    def test_still_enforces_envelope(self):
        n=deepcopy(self.seed)
        n.y-=.08
        q=self.rows[1397]
        self.assertEqual(step(n,q),(0.,0.))
        self.assertEqual(n.reason,'outside tracking envelope')

    def test_route_coordinates(self):
        # Keep this regression on the original 1.15 m route.
        _,_,r=setup(ROOT/'evidence/field426/config')
        self.assertEqual(r['legs'][0]['origin'],(0.,0.))
        self.assertAlmostEqual(r['legs'][0]['length'],1.15)
        self.assertEqual(r['legs'][0]['to'],[0.,1.15])
        self.assertEqual(r['legs'][1]['to'],[-2.77,1.15])
        r['legs'][0]['to'][1]=1.14
        self.assertEqual(resolve_start(r),[0.,0.,90])
        _,_,r=setup(ROOT/'evidence/pre418')
        self.assertEqual(r['legs'][0]['origin'],(0.,.07))
        r.pop('start')
        r['first_leg_m']=1.14
        self.assertEqual(resolve_start(r),[0.,.11,90])

