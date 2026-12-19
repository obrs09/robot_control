"""Bounded, per-leg range fits and independent exposure checks. No IR or motor I/O."""
from collections import deque
from math import cos,hypot,sin
from statistics import median
from field import wrap,clamp


def consensus(rows, minimum=3):
    """Largest rectangle that contains the newest exposure. Work in residual space."""
    if len(rows)<minimum:
        return []
    _,d,a=rows[-1][:3]
    near=[r for r in rows if abs(r[1]-d)<=.085 and abs(r[2]-a)<=.065]
    if len(near)<minimum:
        return []
    if (max(r[1] for r in near)-min(r[1] for r in near)<=.085 and
            max(r[2] for r in near)-min(r[2] for r in near)<=.065):
        return near
    best=[]
    # A maximal rectangle can be slid until each lower edge touches a sample.
    for lo in {r[1] for r in near if r[1]<=d}:
        strip=[r for r in near if lo<=r[1]<=lo+.085]
        if len(strip)<max(len(best),minimum):
            continue
        for angle in {r[2] for r in strip if r[2]<=a}:
            fit=[r for r in strip if angle<=r[2]<=angle+.065]
            if len(fit)>=minimum and near[-1] in fit and (len(fit),[x[0] for x in reversed(fit)])>(
                    len(best),[x[0] for x in reversed(best)]):
                best=fit
    return best


class References:
    def __init__(self):
        self.gains={}
        self.launch=deque(maxlen=32)
        self.provisional=None
        self.clear_leg()

    def clear_leg(self):
        self.views=deque(maxlen=120)
        self.local=None
        self.goal=None
        self.applied=0.
        self.summary=None
        self.confirmed=None

    def remember(self,n,stamp,key,fwd,left,heading,dr,da):
        if stamp<0 or stamp<n.enter or n.range_guard:
            return
        if n.state=='observe' and n.straight and abs(da)<.085 and stamp>=n.still:
            x,y,_=n.route['start']
            tx,ty=n.field.tags[key][:2]
            dist=hypot(tx-x,ty-y)
            # Keep the stationary range separate from other tag and travel histories.
            self.launch.append((stamp,dist-hypot(fwd,left),da,dist))
        if not n.wheels or n.state!='drive' or n.conflicts or abs(da)>.09 or abs(wrap(heading-n.angle))>.12:
            return
        when,wheel=min(n.wheels,key=lambda row:abs(row[0]-stamp))
        if abs(when-stamp)>.055 or stamp<n.wheels[0][0]-.025:
            return
        f=n.filter
        # Project the camera-to-tag vector and rigid camera offset separately.
        a=wrap(heading-n.angle)
        cam=a-f.X[6]
        depth=(fwd-f.cx)*cos(cam)-(left-f.cy)*sin(cam)
        offset=f.cx*cos(a)-f.cy*sin(a)
        if depth>.25 and (not self.views or self.views[-1][0]<stamp-.035):
            self.views.append((stamp,wheel,depth,offset))

    def start_candidate(self,n):
        if (n.i or not n.straight or n.state!='observe' or n.conflicts or n.travel>.005
                or n.leg_fixes<1 or len(self.launch)<5 or n.time-self.launch[-1][0]>.38
                or abs(n.errors()[1])>.035 or abs(n.errors()[2])>.09 or n.uncertainty>.035
                or n.field.clear(n.x,n.y)<n.h['radius']+.045):
            return False
        recent=[q for q in self.launch if q[0]>=max(n.still,n.time-12.)]
        if len(recent)<5 or recent[-1][0]-recent[0][0]<1.:
            return False
        # Fit only on the first observations. The last two cannot tune this gain.
        fit=recent[:-2]
        gain=median(d/(d-r) for _,r,a,d in fit)
        if not .88<=gain<=1.12 or abs(gain-n.filter.X[7+int(n.leg['tag'])])>.035:
            return False
        valid=[(t,(d-r)*gain,d,a) for t,r,a,d in recent if abs((d-r)*gain-d)<.18]
        if len(valid)<5 or len(valid)*2<=len(recent) or valid[-2][0]!=recent[-2][0] or valid[-1][0]!=recent[-1][0]:
            return False
        if max(q[3] for q in valid)-min(q[3] for q in valid)>.065:
            return False
        core=consensus([(t,d-z,a) for t,z,d,a in valid[:-2]])
        if not core:
            return False
        self.provisional=gain
        n.start_views=valid
        n.events.append(dict(t=n.time,leg=1,state=n.state,pose=n.pose,
            reason='fixed start heading verified, bounded wheel baseline',gain=gain,views=len(valid)))
        return True


    def noisy(self,n):
        k=n.distance_scale
        gain=n.filter.X[7+int(n.leg['tag'])]
        points=[c+gain*d-k*(n.wheel_run-w) for _,w,d,c in self.views]
        centre=median(points)
        return median(abs(v-centre) for v in points)>n.h['dock_tolerance']*2/3

    def fit(self,n):
        """One frozen fit per approach. Pairs share exposures, so their count
        is not an independent sample size. Include uncertainty in wheel scale.
        """
        if len(self.views)<16:
            return None
        k=n.distance_scale
        slopes=[(k*(q-u)+c2-c1)/(v-w) for _,u,v,c1 in self.views
                for _,q,w,c2 in self.views if q-u>.75 and v-w>.55]
        if len(slopes)<20:
            return None
        g=median(slopes)
        mad=median(abs(v-g) for v in slopes)
        if abs(g-n.filter.X[7+int(n.leg['tag'])])>.04 or mad>.045:
            return None
        # Heuristic effective count, one independent pair per four frames.
        variance=(1.4826*mad)**2/(len(self.views)/4)+n.filter.P[3][3]
        sd=max(variance,0.)**.5
        # Same tag scale prior as Fusion. Never borrow a different tag's gain.
        return 1.+(g-1.)/(1.+(sd/.048)**2)

    def guide(self,n):
        """Test the independent range against later exposures before a blind spur."""
        rem,cross,angle=n.errors()
        if (not self.views or not .04<rem<.36 or n.state!='drive' or n.conflicts
                or n.range_guard or not n.visual_lock or abs(angle)>.12 or abs(cross)>.035
                or n.leg_fixes<4 or n.i+1>=len(n.route['legs'])
                or not n.route['legs'][n.i+1].get('dock')):
            return
        key=n.leg['tag']
        if self.confirmed!=self.views[-1][0]:
            self.confirmed=self.views[-1][0]
            if self.local is None:
                gain=self.fit(n)
                if gain is None:
                    return
                # The launch panel also trains wheel scale. A large departure
                # from its prior triggers an independent check on another panel.
                # A repeated sight of the launch panel is correlated with it.
                first=n.route['legs'][0].get('tag')
                independent=bool(first and first!=key and abs(n.filter.X[7+int(first)]-1.)>.048)
                active=independent and self.noisy(n)
                self.summary=dict(tag=key,gain=gain,fit_until=self.confirmed,active=active)
                if not active:
                    return
                self.local=(gain,self.confirmed)
            gain,stamp=self.local
            new=[c+d*gain+(w-n.wheel_run)*n.distance_scale
                 for t,w,d,c in self.views if t>stamp]
            self.goal=None
            if len(new)<3 or max(new[-3:])-min(new[-3:])>.06:
                return
            x,y=n.leg['to']
            tx,ty=n.field.tags[key][:2]
            wall=(tx-x)*n.c+(ty-y)*n.s
            if abs(wall*(gain-n.filter.X[7+int(key)]))>.012:
                return
            delta=median(new[-5:])-wall-rem
            if abs(delta)>.03:
                return
            self.gains[key]=gain
            self.goal=clamp(self.applied+delta*.65,.012)
            self.summary.update(checks=len(new),remaining_m=rem+delta,goal_m=self.goal,
                                checked_at=self.confirmed)
        if self.goal is None or n.time-self.confirmed>.60:
            return
        # Correct only along the incoming axis. The existing bounded pose
        # transfer takes effect next tick. No claim of new visual support.
        delta=clamp(self.goal-self.applied,.0008)
        n.filter.X[0]-=delta*n.c
        n.filter.X[1]-=delta*n.s
        self.applied+=delta
        self.summary['applied_m']=self.applied
