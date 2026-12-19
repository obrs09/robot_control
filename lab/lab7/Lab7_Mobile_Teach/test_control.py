import math, unittest, json, io, tarfile
from copy import deepcopy
from unittest.mock import patch
from motion import Controller,validate,summary,wrap,ZERO
from control import command,ROOT,bundle
from robot import Lease

class Base:
    def __init__(self,n,scale=1.):
        self.x,self.y,self.a=1.,-2.,2.9
        self.t=self.v=self.w=0.
        self.odom=(self.x,self.y,self.a,0.,0.)
        self.n=n
        self.scale=scale
        self.k=0
        self.q=[ZERO,ZERO]
    def step(self,u=ZERO,op=''):
        self.k+=1
        self.t=self.k*.05
        result=self.n.tick(self.t,self.odom,u,op)
        self.q.append(result)
        v,w=self.q.pop(0)
        self.v+=.61*(v*self.scale-self.v)
        self.w+=.6*(w*self.scale-self.w)
        self.x+=self.v*.05*math.cos(self.a+self.w*.025)
        self.y+=self.v*.05*math.sin(self.a+self.w*.025)
        self.a=wrap(self.a+self.w*.05)
        if not self.k%2:self.odom=(self.x,self.y,self.a,self.v,self.w)
        return result
    def hold(self,k,cmd=ZERO):
        for _ in range(k):self.step(cmd)

def record():
    n=Controller()
    b=Base(n)
    b.hold(12)
    for i in range(3):
        b.hold(100,(.08,0.))
        b.hold(22,(.08,.18))
        b.step(op='enter')
        b.hold(28)
        assert n.marks==i+1
        b.hold(70,(0.,.45 if i!=1 else -.45))
        b.hold(25)
    b.hold(75,(.08,0.))
    b.step(op='finish')
    b.hold(30)
    assert n.state=='done'
    return n.route

class Check(unittest.TestCase):
    def test_manual(self):
        self.assertEqual(command({'left','up'},False),(.08,.18))
        self.assertEqual(command({'right'},True),(0.,-.24))
        self.assertEqual(command({'stop','up'},False),ZERO)
        self.assertEqual(command(set(),False),ZERO)
    def test_play(self):
        r=record()
        self.assertEqual(summary(r)[-1],'ABC')
        for auto in [True,False]:
            n=Controller(r,auto)
            b=Base(n,.92)
            for _ in range(40):self.assertEqual(b.step(),ZERO)
            b.step(op='enter')
            seen=[]
            for k in range(6400):
                if k==37:
                    self.assertEqual(b.step(op='pause'),ZERO)
                    b.hold(25)
                    self.assertEqual(n.state,'pause')
                    b.step(op='enter')
                if n.state=='station':
                    seen.append(n.info)
                    expected=r['steps'][n.i-1]['path'][-1]
                    self.assertLess(math.dist(expected[1:3],(n.w.x,n.w.y)),.018)
                    for _ in range(599 if auto else 30):self.assertEqual(b.step(),ZERO)
                    self.assertEqual(n.state,'station')
                    b.step(op='enter' if not auto else '')
                    if auto:b.step()
                if n.state=='done':break
                b.step()
            self.assertEqual(n.state,'done')
            self.assertEqual(seen,list('ABC'))
            self.assertLess(math.dist(r['steps'][-1]['path'][-1][1:3],(n.w.x,n.w.y)),.018)
    def test_reject_corrupt(self):
        r=record()
        r['steps'][0]['path'][1][1]+=1
        with self.assertRaises(ValueError):validate(r)
    def test_lease(self):
        sent=[]
        h=json.loads((ROOT/'config/hardware.json').read_bytes())
        l=Lease(h,sent.append)
        l.latest=dict(echo=10.,gate=3,seq=1,cmd=[0.,0.],op='enter')
        self.assertEqual(l.input(10.1,2),(ZERO,''))
        self.assertEqual(l.input(10.1,3),(ZERO,'enter'))
        self.assertEqual(l.input(10.1,3),(ZERO,''))
        l.latest.update(echo=9.,cmd=[.08,0.])
        self.assertEqual(l.input(10.1,3),(ZERO,''))
        with patch('robot.clock',return_value=12):
            l.beat=10
            self.assertEqual(l.send((.08,0.),started=12,odom=12,bumper=12),ZERO)
            self.assertTrue(l.reason)
    def test_packet(self):
        with tarfile.open(fileobj=io.BytesIO(bundle(record()))) as tf:
            self.assertIn('robot.py',tf.getnames())
            self.assertEqual(summary(json.load(tf.extractfile('route.json')))[-1],'ABC')
            self.assertNotIn('navigation.py',tf.getnames())
    def test_empty_mark(self):
        n=Controller()
        b=Base(n)
        b.hold(20)
        b.step(op='enter')
        b.step(op='finish')
        self.assertEqual(n.marks,0)
        self.assertEqual(n.state,'teach')

if __name__=='__main__':unittest.main()

