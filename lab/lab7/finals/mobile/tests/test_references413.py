"""Synthetic exposures only. No driver or hardware needed."""
import io
import unittest
import tarfile
from field import setup
from navigation import Navigator
from references import consensus
from run import bundle


def approach():
    n=Navigator(*setup(),trial=True)
    n.i=2
    n.reset_leg()
    n.state='drive'
    n.visual_lock=True
    n.leg_fixes=7
    n.x,n.y=n.leg['to']
    n.y+=.25
    n.yaw=n.angle
    n.wheel_run=1.55
    n.time=2.
    n.filter.X[10]=1.065
    # Alternating range errors with a full baseline, last 3 checks excluded.
    for i in range(20):
        w=i*.075
        n.refs.views.append((i*.1,w,2.052-w+(.017 if i%2 else -.017),0.))
    return n


class ReferenceTests(unittest.TestCase):
    def test_payload(self):
        with tarfile.open(fileobj=io.BytesIO(bundle())) as pack:
            self.assertIn('references.py',pack.getnames())

    def test_cluster_must_include_newest(self):
        rows=[(0,.01,.001),(1,.02,.004),(2,.035,.002),(3,.4,.002)]
        self.assertFalse(consensus(rows))
        self.assertEqual(len(consensus(rows+[(4,.04,.006)])),4)

    def test_separation_and_held_out_frames(self):
        n=approach()
        s=n.refs
        s.guide(n)
        self.assertIsNotNone(s.local)
        self.assertFalse(s.gains)
        for i in range(3):
            n.time+=.1
            s.views.append((n.time,n.wheel_run,.512,0.))
            s.guide(n)
            if i<2:self.assertEqual(s.applied,0.)
        self.assertIn('6',s.gains)
        self.assertGreater(s.applied,0.)
        self.assertLessEqual(s.applied,.0008)
        self.assertEqual(n.leg_fixes,7)
        for i in range(30):
            n.time+=.05
            s.guide(n)
        self.assertLessEqual(abs(s.applied),.012)
        old=s.applied
        s.guide(n)
        self.assertEqual(old,s.applied)
        n.reset_leg()
        self.assertIsNone(s.local)
        self.assertEqual(s.applied,0.)
        self.assertFalse(s.views)

    def test_inconsistent_near_frames(self):
        n=approach()
        n.refs.guide(n)
        for d in (.520,.519,.39):
            n.time+=.1
            n.refs.views.append((n.time,n.wheel_run,d,0.))
            n.refs.guide(n)
        self.assertEqual(n.refs.applied,0.)
        self.assertFalse(n.refs.gains)

    def test_stationary_baseline_cannot_calibrate_scale(self):
        n=approach()
        n.refs.views=[(t,0.,d,c) for t,w,d,c in n.refs.views]
        self.assertIsNone(n.refs.fit(n))

    def test_start_requires_two_later_views(self):
        n=Navigator(*setup(),trial=True)
        n.time=11.
        n.leg_fixes=1
        n.filter.X[10]=1.08
        n.refs.launch.extend((t,.24,.01,3.14) for t in [2.,4.,6.,10.75])
        self.assertFalse(n.refs.start_candidate(n))
        n.refs.launch.append((10.9,.6,.01,3.14))
        self.assertFalse(n.refs.start_candidate(n))
        n.refs.launch.pop()
        n.refs.launch.append((10.9,.25,.01,3.14))
        self.assertTrue(n.refs.start_candidate(n))
        self.assertFalse(n.straight_fix)
        self.assertFalse(n.check_straight())

    def test_conflict_blocks_fallback(self):
        n=Navigator(*setup(),trial=True)
        n.time=11.
        n.leg_fixes=1
        n.filter.X[10]=1.08
        n.refs.launch.extend((t,.24,.01,3.14) for t in [2.,4.,6.,10.75,10.9])
        n.conflicts.append((10.85,.5,.01))
        self.assertFalse(n.refs.start_candidate(n))
        self.assertIsNone(n.refs.provisional)

