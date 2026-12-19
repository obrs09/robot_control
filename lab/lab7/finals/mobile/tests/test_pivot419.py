"""A recorded jump, controlled counterexamples and both offset outcomes."""
import unittest
from copy import deepcopy
from math import dist
from pivot419 import seed,feed,exercise,history
from field import wrap
from wheel_stream import move
from safety import check

class PivotRecovery(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.n,cls.q,cls.cmd,cls.after=seed()

    def test_incident_and_following_measured_deltas(self):
        n=deepcopy(self.n)
        prior=n.pose
        before=n.filter.P[2][2]
        cmd=feed(n,self.q,self.cmd)
        self.assertEqual(cmd,(0.,.38))
        self.assertEqual(n.state,'turn')
        self.assertGreater(n.filter.P[2][2],before)
        self.assertEqual(n.stream.event['action'],'bridge')
        self.assertLess(dist(prior[:2],n.pose[:2]),.002)
        self.assertAlmostEqual(n.stream.event['raw_rad'],1.7265526692)
        # Zeroing occurred in the old run. Only check input consistency
        # of its next two readings, never infer the new trajectory from them.
        for j,r in enumerate(self.after[:2],1):
            q=dict(self.q,control_s=n.time+.1,odom=r['odom'],odom_stamp_ns=r['stamp_ns'])
            cmd=feed(n,q,cmd)
            self.assertEqual(n.stream.event['fresh'],j)
            self.assertEqual(cmd,(0.,.38))
        self.assertIsNone(n.stream.pending)
        self.assertTrue(n.stream.mapped)
        self.assertLess(dist(prior[:2],n.pose[:2]),.004)
        self.assertLess(abs(wrap(n.yaw-prior[2])),.16)
        self.assertEqual(n.leg_fixes,0)

    def test_only_one_interval_and_no_duplicate_votes(self):
        n=deepcopy(self.n)
        feed(n,self.q,self.cmd)
        pose=n.pose
        duplicate=dict(self.q,control_s=n.time+.05)
        self.assertEqual(feed(n,duplicate,self.cmd),self.cmd)
        self.assertEqual(n.pose,pose)
        self.assertEqual(n.stream.pending['confirmed'],0)
        self.assertIsNone(n.stream.event)
        bad=dict(duplicate,control_s=n.time+.05,odom_stamp_ns=n.stream.stamp+100000000)
        bad['odom']=[9,9,0,0,.5]
        self.assertEqual(feed(n,bad,self.cmd),(0.,0.))
        self.assertEqual(n.state,'fault')

    def test_no_jump_accommodation_outside_verified_pivot(self):
        for why in ('drive','translation','wrong_sign','no_rate','missing','frames','late','touch','already_used','blocked'):
            n=deepcopy(self.n)
            q=deepcopy(self.q)
            cmd=self.cmd
            if why=='drive':n.state='drive'
            if why=='translation':cmd=(.04,.38)
            if why=='wrong_sign':q['odom'][4]*=-1
            if why=='no_rate':q['odom'][4]=0.
            if why=='missing':q['odom_stamp_ns']=0
            if why=='frames':q['odom_frames'][0]='other'
            if why=='late':q['odom_stamp_ns']+=200000000
            if why=='touch':q['touch']='both'
            if why=='already_used':n.stream.used_leg=n.i
            if why=='blocked':cmd=(0.,0.)
            self.assertEqual(feed(n,q,cmd),(0.,0.),why)
            self.assertEqual(n.state,'fault',why)
        self.assertEqual(check(self.n.h,1,1,0,1,True),'stale odometry')
        self.assertIn('lease',check(self.n.h,2,0,2,2,True))

    def test_right_pivot_and_transient_pose(self):
        n=deepcopy(self.n)
        n.angle=wrap(n.yaw-1.3)
        q=deepcopy(self.q)
        old=n.prev
        q['odom'][4]*=-1
        cmd=feed(n,q,(0.,-.38))
        self.assertEqual(cmd,(0.,-.38))
        for k in (1,2):
            q.update(control_s=n.time+.10,odom_stamp_ns=n.stream.stamp+100000000,
                     odom=[*move(old,0.,-.05*(k+1)),0.,-.5])
            cmd=feed(n,q,cmd)
            self.assertEqual(cmd,(0.,-.38))
            if k==1:self.assertEqual(n.stream.event['action'],'restored')
        self.assertIsNone(n.stream.pending)
        self.assertFalse(n.stream.mapped)
        self.assertEqual(n.prev,tuple(q['odom'][:3]))

    def test_full_course_both_offset_outcomes(self):
        rows,_=history()
        for kind in ('single','persistent'):
            d=exercise((19,kind,[row['odom'] for row in rows[-2:]]))
            self.assertTrue(d['ok'],d)

