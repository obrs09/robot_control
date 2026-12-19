from unittest import TestCase
from copy import deepcopy
from return434 import recorded,RUNS,branch
from station import retrace,recover_return
import resume
from speeds import LEGACY


class Return434(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.seed=recorded(RUNS[-1])

    def test_actual_commands(self):
        for seed,tick,zeros in ((self.seed,7918,1087),(recorded(RUNS[0]),7610,1149)):
            n,cmd,_,meta=seed
            self.assertEqual((meta['sample'],meta['zero_ticks']),(tick,zeros))
            self.assertEqual((n.state,cmd[0]),('drive',.04))
            report=meta['proof']
            self.assertGreater(report['projected_3sigma_m'],.06)
            self.assertLessEqual(report['prediction']['max_error_m'],.06)
            self.assertGreaterEqual(report['prediction']['min_margin_m'],0)
            self.assertIn('joint_at',n.return_pivot)

    def test_invalid_returns_never_claim_restart(self):
        n=deepcopy(self.seed[0])
        live=deepcopy(n.filter)
        self.assertTrue(retrace(n)[0])
        self.assertEqual((n.filter.X,n.filter.P,n.filter.pending),(live.X,live.P,live.pending))
        n.filter.P[1][1]=.001
        ok,detail=retrace(n)
        self.assertFalse(ok)
        self.assertEqual(recover_return(n,detail),(0.,0.))
        self.assertEqual(n.state,'replan')
        for _ in range(4):
            n.time+=.4
            self.assertEqual(resume.advance(n,[0]*6,[False]*6,0.,0.),(0.,0.))
            self.assertEqual(n.state,'replan')
            self.assertEqual(n.decision['action'],'return not verified')
        n.filter=live
        n.time+=.4
        resume.advance(n,[0]*6,[False]*6,0.,0.)
        self.assertEqual(n.state,'drive')

    def test_contact_and_wheel_disagreement(self):
        for cause in ('hit','odom','prior'):
            n=deepcopy(self.seed[0])
            if cause=='hit':n.touch_count+=1
            if cause=='odom':n.prev=(n.prev[0]-.2,*n.prev[1:])
            if cause=='prior':n.return_pivot['uncertainty']=.06
            self.assertFalse(retrace(n)[0])

    def test_speed_applies_on_first_changed_tick(self):
        seed=recorded(RUNS[-1],override=dict(LEGACY,verified_return_mps=.033))
        self.assertEqual(seed[1][0],.033)

    def test_exit_to_c_and_finish(self):
        d=branch(self.seed,16)
        self.assertTrue(d['done'],d)
        self.assertLessEqual(d['dock'][0],.018)
