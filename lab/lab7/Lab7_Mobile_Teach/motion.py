"""Teach measured, unwrapped wheel paths. No race navigator or map dependency."""
import math
from bisect import bisect_right

ZERO=(0.,0.)
FORMAT='lab7-teach-1'
clamp=lambda x,m:max(-m,min(m,x))
def wrap(x):return math.atan2(math.sin(x),math.cos(x))

def validate(route):
    if not isinstance(route,dict) or route.get('format')!=FORMAT:raise ValueError('Unknown recording format')
    steps=route['steps']
    if not isinstance(steps,list) or not 1<=len(steps)<=2000:raise ValueError('Empty or oversized recording')
    labels=''
    prev=(0.,0.,0.,0.)
    moved=False
    for step in steps:
        kind=step['kind']
        if kind=='station':
            labels+=step['name']
            if not moved or len(step['name'])!=1 or not 'ABC'.startswith(labels) or not 0<=step['wait_s']<=600:
                raise ValueError('Invalid station')
            moved=False
            continue
        if kind not in ('drive','pivot') or not 2<=len(step['path'])<=30000:raise ValueError('Invalid motion')
        start=step['path'][0]
        for j,p in enumerate(step['path']):
            if len(p)!=4 or not all(math.isfinite(a) for a in p):raise ValueError('Invalid wheel point')
            s,x,y,a=p
            d=math.hypot(x-prev[1],y-prev[2])
            if d>.055 or abs(a-prev[3])>.26 or (j and not 0<=s-prev[0]<=.05501) or (not j and s!=0.):
                raise ValueError('Discontinuous path')
            if j and abs(s-prev[0]-d)>.0001:raise ValueError('Inconsistent wheel distance')
            prev=p
        if kind=='pivot' and prev[0]>.025:raise ValueError('Excessive translation in pivot')
        if kind=='drive' and not .0001<=prev[0]<=15:raise ValueError('Bad drive length')
        if not .0<step['speed']<=(.115 if kind=='drive' else .56):raise ValueError('Invalid teaching speed')
        pos=-1.
        for at,speed in step.get('pace',[]):
            if not pos<=at<=prev[0] or at<0 or not 0<speed<=step['speed']:raise ValueError('Bad pace')
            pos=at
        moved=True
    return route

def summary(route):
    steps=validate(route)['steps']
    return (len(steps),round(sum(q['path'][-1][0] for q in steps if q['kind']=='drive'),3),
            ''.join(q['name'] for q in steps if q['kind']=='station'))

class Wheels:
    def __init__(self):
        self.raw=None
        self.x=self.y=self.a=self.s=0.
        self.still=0.
    def read(self,t,o):
        if len(o)!=5 or not all(map(math.isfinite,o)):raise ValueError('Invalid odometry')
        x,y,a,v,w=o
        if self.raw is None:
            self.origin=o[:3]
            self.raw=o
            self.still=t
        old=self.raw
        ds=math.hypot(x-old[0],y-old[1])
        da=wrap(a-old[2])
        if ds>.055 or abs(da)>.26:raise ValueError('Odometry jump')
        self.raw=tuple(o)
        self.s+=ds
        self.a+=da
        x0,y0,a0=self.origin
        self.x=(x-x0)*math.cos(a0)+(y-y0)*math.sin(a0)
        self.y=(y-y0)*math.cos(a0)-(x-x0)*math.sin(a0)
        if abs(v)>.012 or abs(w)>.055 or ds>.0007 or abs(da)>.003:self.still=t
        return t-self.still>=.28
    def point(self,start):return [self.s-start,self.x,self.y,self.a]

class Controller:
    def __init__(self,route=None,auto=False):
        self.teach=route is None
        self.route={'format':FORMAT,'steps':[]} if self.teach else validate(route)
        self.steps=self.route['steps']
        self.auto=auto
        self.w=Wheels()
        self.state='teach' if self.teach else 'ready'
        self.i=self.marks=self.gate=0
        self.block=self.pending=None
        self.zero_from=self.wait_from=None
        self.active=False
        self.info=''
        self.need_release=False
        self.rest=None
        self.start_requested=False
    def set(self,state):
        self.state=state
        self.gate+=1
        self.zero_from=None
    def tick(self,t,odom,manual=ZERO,op=''):
        quiet=self.w.read(t,odom)
        if self.state=='done':return ZERO
        if self.teach:return self.record(t,manual,op,quiet)
        if op=='pause':self.start_requested=False
        if op=='pause' and self.state=='run':
            self.set('pause')
        if self.state in ('ready','pause','station'):
            if self.rest is None:self.rest=(self.w.x,self.w.y,self.w.a)
            if self.state!='pause' and (math.dist(self.rest[:2],(self.w.x,self.w.y))>.012 or abs(self.w.a-self.rest[2])>.06):
                raise ValueError('Moved while waiting')
            timed=self.state=='station' and self.auto and t-self.wait_from>=self.steps[self.i]['wait_s']
            if op=='enter' and not (self.state=='station' and self.auto):self.start_requested=True
            if not quiet or not (timed or self.start_requested):return ZERO
            self.start_requested=False
            if self.state=='station':
                if self.auto and not timed:return ZERO
                self.i+=1
            self.rest=None
            self.set('run')
            self.last_progress=t
            return ZERO
        if self.i==len(self.steps):
            if quiet:self.set('done')
            return ZERO
        q=self.steps[self.i]
        if q['kind']=='station':
            if quiet:
                self.wait_from=t
                self.info=q['name']
                self.set('station')
            return ZERO
        if not self.active:
            self.active=True
            self.start=self.w.s
            self.last_progress=t
            self.best=1e9
            self.index=0
            self.distances=[p[0] for p in q['path']]
        return self.follow(t,q,quiet)

    def record(self,t,cmd,op,quiet):
        if op=='pause':cmd=ZERO
        if self.need_release:
            if cmd==ZERO:self.need_release=False
            cmd=ZERO
        if op in ('enter','finish') and self.pending is None:
            self.pending=op
            self.set('brake')
        if self.pending:cmd=ZERO
        kind='drive' if cmd[0] else 'pivot' if cmd[1] else ''
        speed=cmd[0] or abs(cmd[1])
        if self.block:
            p=self.w.point(self.start)
            q=self.block
            if p!=q['path'][-1]:q['path'].append(p)
            if kind==q['kind'] and (kind!='pivot' or cmd[1]*self.spin>0) and self.zero_from is None:
                if q['pace'][-1][1]!=speed:q['pace'].append([p[0],speed])
                q['speed']=max(q['speed'],speed)
                return cmd
            if self.zero_from is None:self.zero_from=t
            if not quiet or t-self.zero_from<.28:return ZERO
            if (q['kind']=='drive' and p[0]>.0001) or (q['kind']=='pivot' and abs(p[3]-q['path'][0][3])>.001):
                self.steps.append(q)
                self.i=len(self.steps)
                self.info='Recorded '+q['kind']
            self.block=self.zero_from=None
        if self.pending:
            if not quiet:return ZERO
            good=bool(self.steps and self.steps[-1]['kind']!='station')
            if self.pending=='finish' and self.steps:
                validate(self.route)
                self.set('done')
                return ZERO
            if self.pending=='enter' and good and self.marks<3:
                name='ABC'[self.marks]
                self.steps.append(dict(kind='station',name=name,wait_s=30))
                self.marks+=1
                self.i=len(self.steps)
                self.info='Saved station '+name
            else:self.info='No motion or all stations marked'
            self.pending=None
            self.need_release=True
            self.set('teach')
            return ZERO
        if kind:
            self.start=self.w.s
            self.spin=cmd[1]
            self.block=dict(kind=kind,path=[self.w.point(self.start)],speed=speed,pace=[[0.,speed]])
        return cmd

    def follow(self,t,q,quiet):
        path=q['path']
        end=path[-1]
        w=self.w
        v,omega=w.raw[3:]
        s=w.s-self.start
        a=end[3]-w.a
        if q['kind']=='pivot':
            error=abs(a)
            if s>.025:raise ValueError('Translation during pivot')
            if error<.029 or abs(a-.16*omega)<.021 or self.zero_from is not None:
                cmd=ZERO
            else:
                cmd=(0.,math.copysign(max(.205,min(q['speed'],2.0*error,.52)),a))
            arrived=error<=.034
        else:
            # Interpolate recorded yaw and signed cross-track error at the
            # measured arc length. Use the end plane to prevent cumulative creep.
            j=min(len(path)-2,max(0,bisect_right(self.distances,s)-1))
            p,r=path[j:j+2]
            u=max(0.,min(1.,(s-p[0])/max(.000001,r[0]-p[0])))
            _,x,y,h=[l+u*(b-l) for l,b in zip(p,r)]
            cross=-(w.x-x)*math.sin(h)+(w.y-y)*math.cos(h)
            forward=(end[1]-w.x)*math.cos(end[3])+(end[2]-w.y)*math.sin(end[3])
            remain=end[0]-s
            if remain<.07:remain=min(remain+.016,max(remain-.016,forward))
            error=remain
            if abs(cross)>.10 or abs(h-w.a)>.85:raise ValueError('Wheel path diverged')
            if remain<=max(.003,.16*v) or self.zero_from is not None:
                cmd=ZERO
            else:
                pace=next((v for at,v in reversed(q.get('pace',[])) if at<=s),q['speed'])
                speed=min(pace,.095,max(.029,1.45*remain))
                k=min(len(path)-1,bisect_right(self.distances,s+.035))
                preview=path[k]
                curvature=(preview[3]-h)/max(.012,preview[0]-s)
                rate=speed*curvature+2.1*(h-w.a)-3.6*cross
                cmd=(speed,clamp(rate,.48))
            arrived=remain<=.007
        if cmd==ZERO:
            if self.zero_from is None:self.zero_from=t
            if quiet and t-self.zero_from>=.26:
                self.zero_from=None
                if arrived:
                    self.i+=1
                    self.active=False
                    self.info=''
            elif t-self.zero_from>2.:raise ValueError('Brake failed')
        if error<self.best-.003:
            self.best=error
            self.last_progress=t
        if t-self.last_progress>4.:raise ValueError('No wheel progress')
        return cmd

