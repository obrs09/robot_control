import math
import unittest
from snapshots import load
from wall_check import wall
from recovery import contacted_face,clearance,clear_arc

class Wall47(unittest.TestCase):
    def fixture(self,side):
        n,_=load('physical43')
        sign=1 if side=='right' else -1
        n.relief=dict(side=side,sign=sign)
        n.x,n.y,n.yaw=-.92,1.25-sign*.085,-sign*.14
        n.relief['face']=contacted_face(n)
        return n

    def test_retreat_only_away_from_pressed_face(self):
        for side in ('left','right'):
            n=self.fixture(side)
            self.assertIsNotNone(n.relief['face'])
            self.assertLess(clear_arc(n,n.yaw+math.pi,.036),.012)
            self.assertGreaterEqual(clearance(n,n.yaw+math.pi,.036),.012)
            self.assertLess(clearance(n,n.yaw,.036),.012)
            n.y+=n.relief['sign']*.014
            clearance(n,n.yaw+math.pi,.036)
            self.assertIsNone(n.relief['face'])
            n.y-=n.relief['sign']*.014
            self.assertLess(clearance(n,n.yaw+math.pi,.036),.012)

    def test_corner_and_other_faces_are_never_exempt(self):
        for side in ('left','right'):
            n=self.fixture(side)
            n.field.edges.append((True,n.x-.193,n.y-.2,n.y+.2))
            self.assertLess(clearance(n,n.yaw+math.pi,.036),.012)
            n=self.fixture(side)
            n.x=-.31
            self.assertIsNone(contacted_face(n))
            n=self.fixture(side)
            n.relief['sign']*=-1
            self.assertIsNone(contacted_face(n))

    def test_parallel_wall_no_recontact(self):
        for side in ('left','right'):
            for deg in (4,15):
                for delay in (1,4):
                    result=wall(side,deg,delay)
                    self.assertTrue(result['success'],result)
                    self.assertTrue(.022<=result['reverse_m']<=.036)
                    self.assertGreater(result['progress'],.20)
                    self.assertFalse(result['rehit'])

