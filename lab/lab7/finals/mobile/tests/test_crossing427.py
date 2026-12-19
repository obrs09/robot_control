import unittest
from copy import deepcopy
from math import degrees,dist
from crossing427 import recorded,ss,sample

class JunctionFromCurrentTurn(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.seed=recorded(early=True)

    def test_history_free(self):
        n,prior,j=deepcopy(self.seed)
        self.assertEqual(n.loop_anchor[-1],'2')
        n.observed_panels.clear()
        for i in range(j,j+40):
            q=ss[i]
            prior=sample(n,q,prior)
            if prior!=(0.,0.):break
        self.assertEqual(i+1,4698)
        self.assertEqual(n.state,'turn')
        self.assertEqual(prior[0],0.)
        self.assertLess(prior[1],0.)
        e=n.events[-1]
        self.assertEqual(len(e['verification']),7)
        self.assertLess(max(map(max,e['verification'])),5)
        self.assertAlmostEqual(degrees(e['correction_rad']),3.46,places=2)
        self.assertLess(dist(q['pose'][:2],n.pose[:2]),1.e-6)
        self.assertEqual(n.leg_fixes,0)
        self.assertIsNone(n.wanted_tag())
        self.assertIsNone(n.loop_anchor)
        self.assertTrue(n.exit_pending)
        self.assertFalse(n.stationary_views or n.obs)
        n.state='drive'
        n.exit_panel_after=n.time
        n.tag_update(('3',1.98,-.244,.12))
        self.assertEqual(n.vision,'exposure before exit turn completed')
        self.assertFalse(n.leg_fixes)

    def test_anchor_ignores_old_vertex(self):
        # Repeat the actual leg change with no history and with old route
        # coordinates displaced 10 cm. Neither changes the incoming evidence.
        from navigation import Navigator
        from unittest.mock import patch
        real=Navigator.next_leg
        def change(n):
            if n.i==6:
                n.route['legs'][0]['to'][1]=n.leg['to'][1]-.10
                n.observed_panels.clear()
            return real(n)
        with patch.object(Navigator,'next_leg',change):
            n,c,i=recorded()
        self.assertEqual(i+1,4698)
        self.assertLess(c[1],0.)
        self.assertEqual(n.events[-1]['incoming'],'2')

    def test_no_unsupported_turn(self):
        for case in ('bad depth','wrong tag','no anchor','six frames','unstable','lost'):
            n,prior,j=deepcopy(self.seed)
            if case=='no anchor':n.loop_anchor=None
            count=0
            for q in deepcopy(ss[j:j+95]):
                if q.get('tag'):
                    count+=1
                    if case=='bad depth':q['tag'][1]+=.20
                    if case=='wrong tag':q['tag'][0]='6'
                    if case=='six frames' and count>6 or case=='lost':q['tag']=None
                    if case=='unstable' and count%2:q['tag'][2]-=.047
                prior=sample(n,q,prior)
                self.assertEqual(prior,(0.,0.),case)
                self.assertEqual(n.leg_fixes,0,case)

