"""Keep a continuous odometry frame through one discontinuous pivot sample.
Position and twist share a source. Twist is a bounded one-interval estimate,
never an independent position fix. See pivot419.py for the training envelope.
"""
from math import cos,sin,hypot
from field import wrap

# Outward rounding of the 15 training runs' stamped 10 Hz pivot increments.
DT_MIN,DT_MAX=.09,.11
V_MAX,W_MAX=.029,.74
DS_MAX,DA_MAX=.00067,.086
ERR_S,ERR_A=.00287,.042


def delta(p,q):
    return hypot(q[0]-p[0],q[1]-p[1]),wrap(q[2]-p[2])


def move(p,s,a):
    mid=p[2]+a*.5
    return (p[0]+s*cos(mid),p[1]+s*sin(mid),wrap(p[2]+a))


def relative(old,new,base):
    """Apply the raw rigid-body increment, including its local lateral component."""
    dx,dy=new[0]-old[0],new[1]-old[1]
    rot=base[2]-old[2]
    c,s=cos(rot),sin(rot)
    return (base[0]+c*dx-s*dy,base[1]+s*dx+c*dy,wrap(base[2]+wrap(new[2]-old[2])))


class PivotStream:
    def __init__(self):
        self.raw=self.stamp=self.frames=self.clean=None
        self.pending=None
        self.mapped=False
        self.used_leg=None
        self.event=None

    def read(self,n,o,stamp,frames,command,touch):
        self.event=None
        o=tuple(o)
        frames=tuple(frames or ())
        if not stamp or stamp<0 or len(frames)!=2 or not all(frames):
            if self.pending or self.mapped:raise ValueError('odometry metadata lost')
            self.raw=None
            return o
        if self.raw is None:
            self.raw,self.stamp,self.frames,self.clean=o,stamp,frames,o[:3]
            return o
        if stamp<self.stamp or frames!=self.frames:
            raise ValueError('odometry source changed')
        if stamp==self.stamp:
            if o!=self.raw:raise ValueError('inconsistent odometry timestamp')
            return (*self.clean,*o[3:])
        old=self.raw
        dt=(stamp-self.stamp)*1.e-9
        ds,da=delta(old,o)
        jump=ds*n.h['distance_gain']>.055 or abs(da*n.h['yaw_gain']*n.turn_scale)>.26
        p=self.pending
        clean=relative(old,o,self.clean) if self.mapped else o[:3]
        if p or jump:
            v,w=o[3:]
            timing=DT_MIN<=dt<=DT_MAX
            speeds=all(abs(a[3])<=V_MAX and abs(a[4])<=W_MAX for a in (old,o))
            spin=(command and command[0]==0 and 0<abs(command[1])<=n.h['max_w']
                  and n.state=='turn' and n.i>0 and n.leg.get('tag') and not touch
                  and not n.relief and n.errors()[2]*command[1]<0)
            if not (timing and speeds and spin):
                raise ValueError('odometry jump')
            direction=1 if command[1]>0 else -1
            ds_est=.5*(v+old[3])*dt
            da_est=.5*(w+old[4])*dt
            if p is None:
                # Only bridge an impossible step during established commanded
                # rotation, with enough angle for two new encoder intervals.
                # Bound the actual centre offset, not the sum of wheel jitter.
                base=getattr(n,'spin_origin',None)
                offset=(hypot(self.clean[0]-base[0],self.clean[1]-base[1])
                        *n.h['distance_gain']*n.distance_scale if base else float('inf'))
                if (self.used_leg==n.i or w*direction<=.055 or direction*da_est<=0
                    or abs(n.errors()[2])<=4*DA_MAX or offset+abs(ds_est)+ERR_S>n.h['dock_tolerance']
                    or not (ds>V_MAX*dt+ERR_S or abs(da)>W_MAX*dt+ERR_A)):
                    raise ValueError('odometry jump')
                self.pending=dict(before=old,base=self.clean,prior=self.mapped,
                                  direction=direction,confirmed=0,leg=n.i)
                self.used_leg=n.i
                self.mapped=True
                clean=move(self.clean,ds_est,da_est)
                self.event=dict(action='bridge',dt=dt,raw_m=ds,raw_rad=da,
                                estimated_m=ds_est,estimated_rad=da_est)
                # Include the integration error even if the new origin persists.
                n.uncertainty+=ERR_S
                for j,e in enumerate((ERR_S,ERR_S,ERR_A)):n.filter.P[j][j]+=e*e
                n.tail.fail('odometry frame change')
            else:
                if n.i!=p['leg'] or direction!=p['direction'] or w*direction<-.055:
                    raise ValueError('unconfirmed pivot odometry')
                returned=False
                if jump and not p['confirmed']:
                    # One bad message followed by the original coordinate frame.
                    total,angle=delta(p['before'],o)
                    if total<=2*DS_MAX and 0<=direction*angle<=2*DA_MAX:
                        clean=relative(p['before'],o,p['base']) if p['prior'] else o[:3]
                        self.mapped=p['prior']
                        returned=True
                if not returned and (jump or ds>DS_MAX+ERR_S or abs(da)>DA_MAX or
                                     da*direction<-.003 or abs(da-da_est)>ERR_A):
                    raise ValueError('unconfirmed pivot odometry')
                if returned or da*direction>.003:
                    p['confirmed']+=1
                else:
                    raise ValueError('no pivot feedback')
                self.event=dict(action='restored' if returned else 'confirm',
                                fresh=p['confirmed'],dt=dt,mapped=self.mapped)
                if p['confirmed']==2:self.pending=None
        self.raw,self.stamp,self.clean=o,stamp,clean
        return (*clean,*o[3:])
