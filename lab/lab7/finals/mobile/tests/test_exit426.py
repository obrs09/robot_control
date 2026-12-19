from copy import deepcopy
from unittest import TestCase
from unittest.mock import patch
from math import sin,cos,atan2,hypot
from exit426 import recorded,branch,ss
from tail import exit_heading
from run import bundle
import io,tarfile

class ExitRecovery(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.seed=recorded()

    def test_recorded_gate(self):
        n,cmd,i=self.seed
        self.assertEqual(i+1,3135)
        self.assertEqual(cmd,(0.,0.))
        self.assertEqual(len(n.heading_check['views']),2)
        self.assertEqual(n.leg_fixes,0)
        self.assertEqual(n.heading_check['phase'],'collect')
        self.assertGreater(ss[i]['cmd'][0],0)

    def test_wheel_counterfactual(self):
        with patch('navigation.exit_heading',lambda *a:None):
            n,cmd,i=recorded()
        self.assertEqual(i+1,3450)
        p=n.tail.progress
        self.assertGreater(p['gross_m']-p['expected_m'],.036)
        self.assertAlmostEqual(p['error_m'],-.018182001,places=6)
        self.assertGreater(cmd[0],0.)
        self.assertTrue(n.tail.available(n))
        n.path_s+=.100
        self.assertFalse(n.tail.available(n))

    def test_turn_sign_and_fresh_confirmation(self):
        d=branch(self.seed,19)
        self.assertTrue(d['passed'])
        self.assertLess(d['correction'],0)
        self.assertGreater(d['first'][1],0)
        self.assertLess(abs(d['first'][2]),4.)

    def test_opposite_sign_and_rejected_holdouts(self):
        for contradict in (False,True):
            n=deepcopy(self.seed[0])
            n.heading_check=None
            n.events.clear()
            original=n.pose
            tx,ty=n.field.tags['5'][:2]
            a=atan2(ty-n.y,tx-n.x)-n.yaw
            d=hypot(tx-n.x,ty-n.y)
            for i in range(7):
                delta=-.16 if contradict and i>=4 else .16
                n.time+=.2
                obs=('5',d*cos(a-delta),d*sin(a-delta),.08)
                n.tag_residual=dict(range_error_m=0.,bearing_error_rad=delta)
                n.vision='filter outlier'
                self.assertEqual(exit_heading(n,obs,0.,0.),(0.,0.))
                if i<6:self.assertEqual(n.pose,original)
            self.assertEqual(n.leg_fixes,0)
            self.assertEqual(n.pose[:2],original[:2])
            if contradict:
                self.assertEqual(n.pose,original)
            else:
                self.assertGreater(n.yaw,original[2])
                self.assertEqual(n.state,'turn')
                n.transition('drive')
                self.assertEqual(exit_heading(n,None,0.,0.),(0.,0.))

    def test_missing_uses_junction_reference(self):
        d=branch(self.seed,19,'missing')
        self.assertTrue(d['passed'])
        self.assertIsNone(d['correction'])
        self.assertEqual(d['tail']['reference']['tag'],'2')
        self.assertEqual(d['fixes'],0)

    def test_payload(self):
        with tarfile.open(fileobj=io.BytesIO(bundle())) as tar:
            self.assertIn(b'exit_heading',tar.extractfile('tail.py').read())
            self.assertFalse(any('field425' in k for k in tar.getnames()))

