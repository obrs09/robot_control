import io
import tarfile
import unittest
from copy import deepcopy
from unittest.mock import patch

from empirical import drive
from field import setup
from navigation import Navigator
import run


class TagFiveOptional(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        original=Navigator.tick
        def observe(n,*args,**kwargs):
            if n.i==10 and n.state=='drive' and not hasattr(cls,'before'):
                cls.before=deepcopy(n),deepcopy(args),deepcopy(kwargs)
            return original(n,*args,**kwargs)
        with patch.object(Navigator,'tick',observe):
            cls.result=drive(19,omit='5',trace=True)

    def test_full_tail_without_fabricating_fixes(self):
        d=self.result
        self.assertEqual(d['result'],'done')
        self.assertFalse(d['contact'])
        self.assertTrue(d['stationary'])
        self.assertNotIn('5',d['exposures'])
        self.assertEqual(d['exit_fixes'],{11:0,14:0})
        self.assertGreater(d['stop']['support_m'],4.98)
        self.assertEqual(list(d['waits']),['A','B','C'])
        self.assertTrue(all(x>=30 for x in d['waits'].values()))
        t=d['wheel_tail']
        self.assertEqual(t['odometry_legs'],[11,14])
        self.assertEqual([r['station'] for r in t['returns']],['B','C'])
        self.assertIsNone(t['loss'])
        self.assertEqual(t['anchor']['leg'],8)
        self.assertGreaterEqual(t['anchor']['fixes'],3)
        self.assertTrue(all(x<=.018 and y<=4 for x,y in d['docks'].values()))

    def test_no_anchor_keeps_original_exit_check(self):
        n,a,k=deepcopy(self.before)
        n.tail.fail('unverified B return')
        self.assertEqual(n.tick(a[0]+9,*a[1:],**k),(0.,0.))
        self.assertEqual(n.reason,'station exit tag not confirmed')

    def test_inconsistent_wheel_or_inflated_variance(self):
        for issue in ['distance','lateral','yaw','variance','conflict']:
            n,_,_=deepcopy(self.before)
            self.assertTrue(n.tail.available(n))
            if issue=='distance':n.path_s+=.1
            if issue=='lateral':n.x+=.10
            if issue=='yaw':n.filter.P[2][2]=1.
            if issue=='variance':n.filter.P[1][1]=1.
            if issue=='conflict':n.conflicts.append((n.time,.45,.35))
            self.assertFalse(n.tail.available(n),issue)

    def test_contact_or_jump_cannot_be_overridden(self):
        for contact in [True,False]:
            n,a,k=deepcopy(self.before)
            o=list(a[1])
            if not contact:o[0]+=.15
            self.assertEqual(n.tick(a[0],o,a[2],a[3],contact,None,**k),(0.,0.))
            self.assertEqual(n.reason,'physical bumper' if contact else 'odometry jump')

    def test_change_of_topology_disables_prior(self):
        _,_,r=setup()
        legs=r['legs'][-7:]
        self.assertTrue(self.before[0].tail.topology(legs))
        legs[-2]['to'][1]+=.1
        self.assertFalse(self.before[0].tail.topology(legs))

    def test_projection_does_not_consume_pending_measurements(self):
        n,_,_=deepcopy(self.before)
        f=n.filter
        state=deepcopy((f.X,f.P,f.pending,f.last))
        expected=deepcopy(f)
        for step in expected.pending:expected.propagate(*step)
        for k,s in enumerate(f.motion_sigma()):
            self.assertAlmostEqual(s**2,expected.P[k][k])
        self.assertEqual(state,(f.X,f.P,f.pending,f.last))

    def test_robot_payload(self):
        with tarfile.open(fileobj=io.BytesIO(run.bundle())) as tar:
            self.assertIn('tail.py',tar.getnames())
            self.assertFalse(any(name.startswith('recordings/') for name in tar.getnames()))

