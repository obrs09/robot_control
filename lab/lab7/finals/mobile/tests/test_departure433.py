"""Field regression at C and counterexamples for the same motion guard."""
from copy import deepcopy
from unittest import TestCase
from finals430 import prefix, drive
from recovery import ZERO


class Departure433(TestCase):
    def test_actual_c_turn_keeps_pose_and_finishes(self):
        n,cmd,samples,end=prefix('C')
        self.assertEqual(len(samples),7798)
        self.assertEqual(end['reason'],'departure swept path unverified')
        self.assertEqual(samples[-1]['state'],'fault')
        self.assertEqual((n.i+1,n.state,cmd),(13,'turn',ZERO))
        self.assertAlmostEqual(n.spin_travel,.01802284363348,places=10)
        self.assertAlmostEqual(n.pivot_trace['drift_m'],.000285919934,places=10)
        self.assertAlmostEqual(n.pivot_peak,.00265774,places=7)
        self.assertAlmostEqual(n.uncertainty,samples[-1]['uncertainty']+
                               .015*.00022162029377+.004*.03171099018,places=8)
        for k in range(15,20):
            result=drive('C',k)
            self.assertTrue(result['done'],result)
            self.assertGreater(result['first_forward_s'],.24)
            self.assertGreater(result['min_gap_m'],0.)
            self.assertEqual(result['trace'][0][1:3],(13,'drive'))

    def test_unsigned_distance_cannot_end_or_interrupt_turn(self):
        seed,cmd,*_=prefix('C')
        for amount in (.0179,.018,.0181,.036,.072):
            n=deepcopy(seed)
            n.spin_travel=amount
            for _ in range(6):
                cmd=n.tick(n.time+.1,(*n.prev,0.,0.),n.h['ir_baseline'],previous_cmd=cmd)
                self.assertIn(n.state,('turn','drive'))
                if n.state=='drive':break
            self.assertEqual(n.state,'drive')
            self.assertEqual(n.travel,0.)
            self.assertAlmostEqual(n.return_pivot['pivot_m'],seed.pivot_trace['path_m'])

    def test_contact_slide_and_velocity_still_brake(self):
        seed,cmd,*_=prefix('C')
        for hit,dx,speed in [('right',0.,0.),('left',0.,0.),(None,.01,0.),(None,0.,.1)]:
            n=deepcopy(seed)
            x,y,a=n.prev
            out=n.tick(n.time+.1,(x+dx,y,a,speed,0.),n.h['ir_baseline'],touch=hit,previous_cmd=cmd)
            self.assertEqual((out,n.state),(ZERO,'fault'))
