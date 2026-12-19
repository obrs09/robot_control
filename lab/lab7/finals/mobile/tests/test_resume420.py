"""Nonterminal recovery decisions, including the 4.19 measured handoff."""
from copy import deepcopy
from math import sin,cos,dist,hypot
import unittest
import resume
from navigation import Navigator
from field import setup,wrap
from return420 import incident,branch

class Retry(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.seed=incident()

    def test_exact_transition(self):
        n,cmd,i,rows=self.seed
        self.assertEqual((i+1,n.i+1,n.state),(3118,7,'turn'))
        self.assertLess(dist(n.pose,rows[i]['pose']),1e-7)
        self.assertEqual(rows[i]['cmd'],[0.,-.36])
        self.assertEqual(cmd,(0.,-.38))
        self.assertGreater(n.join_plan['exit_gap_m'],.018+n.uncertainty)
        self.assertEqual(n.leg_fixes,0)

    def test_late_tag(self):
        blind=branch(self.seed,19,True)
        self.assertIsNone(blind['first'])
        self.assertEqual((blind['result'],blind['fixes']),('replan',0))
        late=branch(self.seed,19,True,restore=True)
        self.assertIn('replan',[q[2] for q in late['transitions']])
        self.assertTrue(late['success'],late)

    def corner(self,i,sign):
        n=Navigator(*setup())
        n.i=i
        n.reset_leg()
        x,y=n.leg['to']
        n.x=x-.053*n.c
        n.y=y-.053*n.s
        n.yaw=wrap(n.angle+.49*sign)
        n.search_sign=sign
        n.leg_fixes=10
        n.visual_lock=True
        n.prev=n.pose
        return n

    def test_mirrored_handoff(self):
        for i,s in [(5,-1),(1,1)]:
            n=self.corner(i,s)
            p=n.pose
            v,w=resume.transfer(n,0.,s*.25)
            self.assertEqual((n.i,n.pose,v),(i+1,p,0.))
            self.assertGreater(w*s,0.)
            self.assertEqual(n.leg_fixes,0)
            self.assertIsNotNone(n.join_plan)

    def test_no_unsupported_transfer(self):
        for issue in ('conflict','direction','moving','blocked','stale','uncertain','wrong way'):
            n=self.corner(5,-1)
            if issue=='conflict':n.conflicts.append((n.time,.5,.5))
            if issue=='direction':n.search_sign=1
            if issue=='blocked':n.field.clear=lambda x,y:.17
            if issue=='stale':n.path_s+=1.
            if issue=='uncertain':n.uncertainty=.06
            self.assertIsNone(resume.transfer(n,.05 if issue=='moving' else 0.,
                                               .3 if issue=='wrong way' else -.3),issue)
            self.assertEqual(n.i,5)
            self.assertIsNone(n.join_plan)

    def test_stall_brake_and_retry(self):
        n=Navigator(*setup())
        od=[0.,0.,0.,0.,0.]
        for k in range(90):
            cmd=n.tick(k*.05,od,n.h['ir_baseline'])
            if n.state=='replan':break
        self.assertEqual((n.reason,cmd),('drive stalled',(0.,0.)))
        for j in range(1,12):cmd=n.tick((k+j)*.05,od,n.h['ir_baseline'])
        self.assertEqual(n.state,'drive')
        self.assertGreater(cmd[0],0.)
        self.assertEqual(n.i,0)

    def test_station_correction_keeps_original_tolerance(self):
        n=Navigator(*setup())
        n.i=3
        n.reset_leg()
        x,y=n.leg['to']
        n.x,n.y,n.yaw=x-.002,y+.025,n.angle
        n.prev=n.pose
        n.transition('square')
        self.assertEqual(n.arrived(),(0.,0.))
        self.assertEqual(n.state,'replan')
        od=list(n.prev)+[0.,0.]
        states=set()
        for k in range(1,501):
            v,w=n.tick(k*.05,od,n.h['ir_baseline'])
            states.add(n.state)
            if n.state in ('fault','dwell'):break
            angle=od[2]+.025*w
            od=[od[0]+.05*v*cos(angle),od[1]+.05*v*sin(angle),wrap(od[2]+.05*w),v,w]
        self.assertTrue({'join_turn','join_drive','square'}<=states,states)
        self.assertEqual((n.i,n.state),(3,'dwell'),(states,n.pose,n.reason))
        self.assertLessEqual(hypot(*n.errors()[:2]),.018)
        self.assertLessEqual(abs(n.errors()[2]),.035)

    def test_safety_during_retry_and_release(self):
        for case in ('contact','nan','jump'):
            n=deepcopy(self.seed[0])
            n.replan('retry')
            od=list(n.prev)+[0.,0.]
            if case=='nan':od[1]=float('nan')
            if case=='jump':od[0]+=.10
            n.stream.mapped=False
            self.assertEqual(n.tick(n.time+.05,od,n.h['ir_baseline'],contact=case=='contact'),(0.,0.))
            self.assertEqual(n.state,'fault')
            self.assertEqual(n.tick(n.time+1,od,n.h['ir_baseline']),(0.,0.))
        for released in (False,True):
            n=self.corner(5,-1)
            n.state='relief_check'
            n.relief=dict(released=released,contact=True)
            self.assertEqual(n.replan('escape footprint blocked'),(0.,0.))
            self.assertEqual(n.state,'replan' if released else 'fault')
            if released:self.assertIsNone(n.relief)

    def test_turn_for_view_does_not_release_translation(self):
        n=Navigator(*setup())
        n.i=5
        n.reset_leg()
        n.x,n.y,n.yaw=-2.77,.5,n.angle+.38
        n.prev=n.pose
        n.replan('vision needed','vision')
        od=list(n.prev)+[0.,0.]
        seen=set()
        for k in range(1,100):
            v,w=n.tick(k*.05,od,n.h['ir_baseline'])
            seen.add(n.state)
            self.assertEqual(v,0.)
            od[2]=wrap(od[2]+.05*w)
            od[4]=w
        self.assertIn('view_turn',seen)
        self.assertEqual(n.state,'replan')
        self.assertLess(abs(n.errors()[2]),.04)

