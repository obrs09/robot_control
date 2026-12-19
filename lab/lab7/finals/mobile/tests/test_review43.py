"""Reproductions of V4.2 review findings. No ROS, SSH or actual motor output."""
import unittest
from unittest.mock import patch
from navigation import Navigator,ZERO
from field import setup,ROOT
from straight import load_start
from robot import Lease

def lane(leg=6,rem=.50):
    n=Navigator(*setup(),straight=load_start(ROOT/'config'))
    n.i=leg
    n.reset_leg()
    n.leg_fixes=8
    n.state='drive'
    n.x,n.y=n.leg['to']
    n.x-=rem*n.c
    n.y-=rem*n.s
    n.yaw=n.angle
    n.travel=n.leg['length']-rem
    n.ir_stamp=n.time=1.
    return n

class Review(unittest.TestCase):
    def test_late_side_encounter_on_either_side(self):
        for sign in (-1,1):
            for rem in (.5,.18):
                n=lane(rem=rem)
                for diagonal in (37.,38.,39.,37.,39.):
                    n.ir_stamp+=.1
                    z=[0.]*6
                    flags=[False]*6
                    i=5 if sign>0 else 0
                    z[i]=510/n.ratios[i]
                    flags[i]=True
                    z[4 if i else 1]=diagonal
                    v,w=n.arbitrate(z,flags,*n.errors(),.04,0.,.04)
                    self.assertGreater(v,0.)
                    self.assertGreater(w*sign,0.)
                    self.assertEqual(n.decision['action'],'side_shift')
                self.assertNotEqual(n.arbitrate([0,0,300,300,0,0],[False]*6,*n.errors(),.04,0.,.04),ZERO)
                self.assertEqual(n.state,'drive')

    def test_both_forward_returns_must_clear(self):
        for signals in ((75,75),(80,72),(72,80)):
            n=lane(rem=.15)
            for i in range(3):
                n.time+=.05
                n.ir_stamp+=.05
                self.assertNotEqual(n.arbitrate([0,0,*signals,0,0],[False]*6,*n.errors(),.04,0.,.04),ZERO)
                self.assertIsNone(n.detour)
            self.assertEqual(n.mode,'seek_opening')
        for j in (2,3):
            n=lane(rem=.15)
            z=[0.]*6
            z[j]=75.
            _,w=n.arbitrate(z,[False]*6,*n.errors(),.04,0.,.04)
            self.assertGreater(w*(1 if j==3 else -1),0.)

    def test_no_dwell_or_finish_while_translating(self):
        for i in (3,8,11,13):
            for velocity in (0.,.03):
                n=lane(i,0.)
                n.transition('square')
                for k in range(8):
                    self.assertEqual(n.tick(1.+.05*k,[.0015*k,0,0,velocity,0.],n.h['ir_baseline']),ZERO)
                    self.assertEqual(n.state,'square')
                for k in range(8,16):
                    n.tick(1.+.05*k,[.0105,0,0,0.,0.],n.h['ir_baseline'])
                self.assertEqual(n.state,'done' if i==13 else 'dwell')

    def test_publish_gate_latches_and_records_actual_command(self):
        for kind in ('old_tick','old_odom','old_ir','heartbeat','contact','normal'):
            sent=[]
            lease=Lease(setup()[1],sent.append)
            lease.beat=8. if kind=='heartbeat' else 9.98
            if kind=='contact':
                lease.halt('physical bumper')
            with patch('robot.clock',return_value=10.):
                actual=lease.send((.04,.10),started=9.6 if kind=='old_tick' else 9.95,
                                  odom=9. if kind=='old_odom' else 9.95,
                                  bumper=9. if kind=='old_ir' else 9.95)
                self.assertEqual(actual,sent[-1])
                if kind=='normal':
                    self.assertEqual(actual,(.04,.10))
                else:
                    self.assertEqual(actual,ZERO)
                    lease.beat=10.
                    self.assertEqual(lease.send((.04,0.),started=10.,odom=10.,bumper=10.),ZERO)

