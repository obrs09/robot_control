import unittest
from copy import deepcopy
from a_check import seed
from approach_check import drive_leg

class BrakeDrift(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.start=seed()

    def setUp(self):
        self.n,_,self.x,_=deepcopy(self.start)

    def tick(self,da=0.,v=0.,w=0.,contact=False,dt=.05):
        od=list(self.x['odom'])
        od[2]+=da
        od[3:]=[v,w]
        return self.n.tick(self.n.time+dt,od,self.x['ir'],self.x['flags'],contact=contact)

    def test_continuous_left_turn_from_real_brake(self):
        n=self.n
        self.assertEqual((self.x['state'],n.state,n.i),('fault','corner_entry',2))
        self.assertLess(n.errors()[2],-.16)
        ref=n.corner_origin
        first=self.tick()
        self.assertEqual(first[0],0.)
        self.assertGreater(first[1],0.)
        self.assertEqual(n.i,2)
        self.assertEqual(self.tick(.02,w=.25),first)
        self.assertEqual((n.state,n.i,n.pivot_reference),('turn',3,ref))
        self.assertEqual(self.tick(.04,w=.25),first)

    def test_wrong_motion_or_contact(self):
        for args in (dict(da=-.03),dict(v=.04),dict(contact=True)):
            with self.subTest(args=args):
                self.n=deepcopy(self.start[0])
                self.assertEqual(self.tick(**args),(0.,0.))
                self.assertEqual(self.n.state,'fault')

    def test_timeout_replans(self):
        self.assertEqual(self.tick(dt=1.6),(0.,0.))
        self.assertEqual((self.n.state,self.n.i),('replan',2))

    def test_lost_support(self):
        self.n.uncertainty=.08
        self.assertEqual(self.tick(),(0.,0.))
        self.assertEqual((self.n.state,self.n.i),('replan',2))

    def test_rollout(self):
        for delay in (1,4):
            for gain in (1.,1.035):
                r=drive_leg(self.start,delay,.04,gain)
                self.assertTrue(r['success'],r)
        r=drive_leg(self.start,2,.02,1.,blocked=True)
        self.assertGreater(r['min_gap_m'],0.)
        self.assertEqual(r['state'],'replan')
        self.assertFalse(r['success'])

