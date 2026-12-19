"""Bounded wheel navigation on the fixed B -> C -> finish route.
The wheel checks prove internal consistency, not absolute ground position.
Wheel checks never inject observations. The separate stationary heading
check uses only camera measurements, verified pose and measured rotations.
"""
from math import dist, hypot, isfinite, pi
from field import wrap


def restart_motion(n,r,reason='recheck motion model after exit disagreement'):
    """Break correlations from the old trajectory after independently
    detected slippage. Restore the commissioning priors (or saved scale),
    never an inferred pose. Do not shrink parameter variances."""
    if 'old_motion' in r:return
    from visual import Fusion
    r['old_motion']=n.filter.X[3:6]
    prior=Fusion(n.pose,n.field,n.h,getattr(n,'initial_distance_scale',1.))
    if n.panels:
        prior.X[4]=n.panels['spin']
        prior.P[4][4]=n.panels['spin_spread']**2
    for f in (n.filter,getattr(n.tail,'reverse_filter',None)):
        if f is None:continue
        for i in (3,4,5):
            f.X[i]=prior.X[i]
            for j in range(len(f.X)):
                if j!=i:f.P[j][i]=f.P[i][j]=0.
            f.P[i][i]=max(f.P[i][i],prior.P[i][i])
    n.distance_scale,n.turn_scale=n.filter.X[3:5]
    n.events.append(dict(t=n.time,leg=n.i+1,state=n.state,pose=n.pose,
              reason=reason,
              previous_motion=r['old_motion'],motion=n.filter.X[3:6]))

def exit_heading(n,obs,v,w):
    """Independent yaw-only check at a verified return. No new x/y, no camera
    calibration writes, no implied tag votes. Run before odometry can release
    the straight. Reconfirm the result from the corrected physical heading.
    """
    from copy import deepcopy
    from statistics import median
    if n.state!='drive' or n.leg.get('tag')!='5':return
    r=n.heading_check
    if r and r['phase']=='verify':
        if n.leg_fixes and not n.conflicts:
            r['phase']='verified'
            n.events.append(dict(t=n.time,leg=n.i+1,state=n.state,pose=n.pose,
                                reason='Tag 5 confirmed after physical alignment',fixes=n.leg_fixes))
            return
        if n.time-n.enter>8.:return n.replan('new view required after heading correction','vision')
        return (0.,0.)
    if r and r['phase']!='collect':return
    if n.leg_fixes or n.travel>.005 or not n.reacquiring:return
    t=n.time
    if r and t-r['start']>3.:
        r['phase']='abstained'
        n.events.append(dict(t=t,leg=n.i+1,state=n.state,pose=n.pose,
                             reason='no coherent exit yaw, retain wheel estimate'))
        return
    hold=(0.,0.) if r else None
    if not obs or not n.tag_residual:return hold
    if n.vision not in ('outlier','filter outlier'):
        if r:
            r['views'].clear()
            r.pop('train',None)
        return hold
    key,u,b,age=obs
    stamp=t-age
    z=n.tag_residual
    dr,delta=z['range_error_m'],z['bearing_error_rad']
    tail=n.tail
    if r and abs(dr)>.045 and abs(dr)<.15 and .075<abs(delta)<=.21:
        # A single depth spike is not a heading vote or a new motion segment.
        return hold
    if (key!='5' or not tail.anchor or not tail.checks or not tail.available(n)
            or n.exit_still_since is None or stamp<max(n.enter,n.exit_still_since)
            or abs(v)>.012 or abs(w)>.055 or abs(dr)>.045 or not .075<abs(delta)<=.21
            or abs(n.errors()[1])>.035 or n.field.clear(n.x,n.y)-n.h['radius']<.035
            or n.conflicts or n.range_guard or n.relief or n.search_sign or n.detour
            or abs(delta)>.05*(n.turn_radians-tail.anchor.get('turn_rad',n.turn_radians))):
        if r:
            r['views'].clear()
            r.pop('train',None)
        return hold
    tx,ty=n.field.tags[key][:2]
    dx,dy=tx-n.x,ty-n.y
    d=hypot(dx,dy)
    if d<.37 or n.field.ray(n.x,n.y,dx/d,dy/d)<d-.003:return hold
    if r is None:
        n.heading_check=r=dict(phase='collect',start=t,views=[],at=n.path_s)
    views=r['views']
    if views and stamp-views[-1][0]<.105:return (0.,0.)
    if views and stamp-views[-1][0]>.5:
        views.clear()
        r.pop('train',None)
    if n.path_s-r['at']>.005:return n.stop('movement during exit bearing verification')
    views.append((stamp,dr,delta,u,b))
    del views[:-15]
    n.decision=dict(action='check stationary Tag 5 yaw',frames=len(views),residual_rad=delta)
    if (len(views)>=2 and tail.checks[-1].get('pivot_review') and
            abs(views[-1][2]-views[-2][2])<=.016 and abs(views[-1][1]-views[-2][1])<=.030):
        # Both excessive encoder motion on the U-turn and separate, consistent
        # optical disagreements are needed for the early prior restart.
        restart_motion(n,r)
    if len(views)<4:return (0.,0.)
    # Freeze a hypothesis on four early frames. Test later exposures
    # independently against that hypothesis; never fit on the holdouts.
    if 'train' not in r:
        from itertools import combinations
        for group in combinations(views[-5:],4):
            _,depths,angles,_,_=zip(*group)
            if max(depths)-min(depths)<=.030 and max(angles)-min(angles)<=.016:
                r['train']=group
                break
        if 'train' not in r:return (0.,0.)
    train=r['train']
    shift=median(a[2] for a in train)
    tests=[v for v in views if v[0]>train[-1][0]]
    if len(tests)<3 or tests[-1][0]-train[0][0]<.9:return (0.,0.)
    if abs(wrap(n.yaw+shift-n.angle))>.21:return (0.,0.)
    # At least three later frames and a majority must pass the EKF at the same
    # stationary prior. The temporary posterior never enters navigation.
    checks=[]
    for _,_,angle,x,y in tests:
        f=deepcopy(n.filter)
        f.X[2]=wrap(f.X[2]+shift)
        if abs(wrap(angle-shift))<=.016 and f.update_current(key,x,y):
            checks.append(f.scores)
    if len(checks)<3 or len(checks)*2<=len(tests):return (0.,0.)
    n.yaw=wrap(n.yaw+shift)
    n.filter.X[2]=wrap(n.filter.X[2]+shift)
    restart_motion(n,r)
    n.obs.clear()
    n.stationary_views.clear()
    n.exit_views.clear()
    n.sensor_history.clear()
    n.exit_still_since=None
    r.update(phase='verify',shift=shift)
    out=n.transition('turn','stationary Tag 5 yaw verified, align before driving')
    n.events[-1].update(correction_rad=shift,views=views,train=train,holdout_scores=checks,previous_motion=r["old_motion"],motion=n.filter.X[3:6])
    return out

class WheelTail:
    def __init__(self):
        self.anchor=None
        self.stage=None
        self.origin=None
        self.loss=None
        self.used=[]
        self.checks=[]
        self.bounds=None

    def fail(self,reason):
        if self.anchor and not self.loss:
            self.loss=reason
        self.stage=None

    @staticmethod
    def topology(legs):
        if len(legs)!=7:return False
        a,b,rb,s,c,rc,f=legs
        return (a.get('tag')=='3' and b.get('dock')=='B' and c.get('dock')=='C'
                and s.get('tag')==f.get('tag')=='5' and f.get('finish')
                and a['to']==rb['to'] and s['to']==rc['to']
                and all(abs(wrap(leg['angle']-angle))<1.e-6 for leg,angle in
                    zip(legs,(pi/2,pi,0.,-pi/2,0.,pi,-pi/2))))

    def checkpoint(self,n):
        legs=n.route['legs']
        i=n.i
        tol=n.h['dock_tolerance']
        err=hypot(*n.errors()[:2])
        if i==len(legs)-7 and self.topology(legs[i:]):
            if (n.panels and n.visual_lock and n.leg_fixes>=3 and n.path_s-n.last_support<=.45
                    and not n.conflicts and not n.range_guard and n.uncertainty<=.035
                    and err<=tol and abs(n.errors()[2])<=.16 and n.prev):
                self.anchor=dict(pose=n.pose,path_m=n.path_s,fixes=n.leg_fixes,
                                 last_tag_m=n.last_support,leg=i+1,touches=n.touch_count,drive_m=n.drive_path,turn_rad=n.turn_radians)
                self.origin=(n.pose[:2],n.drive_path)
                self.stage=i+1
            return
        if self.stage is None:return
        if self.stage!=i or err>tol or n.conflicts or n.range_guard:
            return self.fail('checkpoint not verified')
        if 'dock' in n.leg:
            if n.state!='dwell' or not n.return_anchor:
                return self.fail('dock not verified')
        elif 'dock' in legs[i-1]:
            xy,start=self.origin
            loop=n.drive_path-start
            closure=dist(n.pose[:2],xy)
            expected=legs[i-1]['length']+n.leg['length']
            self.checks.append(dict(station=legs[i-1]['dock'],loop_m=loop,
                                    expected_m=expected,closure_m=closure,
                                    projected_return=bool(n.return_pivot and n.return_pivot.get('projected_return')),
                                    pivot_review=bool(n.return_pivot and n.return_pivot.get('rolling',n.return_pivot.get('reviewed')))))
            if not n.return_anchor or abs(loop-expected)>2*tol or closure>tol:
                return self.fail('wheel return inconsistent')
        else:
            self.origin=(n.pose[:2],n.drive_path)
        self.stage=i+1

    def available(self,n):
        if self.stage!=n.i or n.i<self.anchor['leg']+2:return False
        if n.conflicts or n.range_guard or n.relief or not n.visual_lock:
            return False
        # The route need not match a stopwatch. Check actual path against
        # projected progress, with the existing endpoint tolerance at both ends.
        rem,cross,_=n.errors()
        expected=sum(q['length'] for q in n.route['legs'][self.anchor['leg']:n.i+1])-rem
        along=n.drive_path-self.anchor.get('drive_m',self.anchor['path_m'])
        ref=getattr(self,'reference',None)
        gross_error=along-expected
        if ref and 'drive_m' in ref and ref['leg']<=n.i:
            # A completed independent camera check bounds the NEXT segment.
            # Retain the entire incoming history and the separate loop checks.
            legs=n.route['legs'][ref['leg']:n.i+1]
            expected=dist(ref['pose'][:2],legs[0]['to'])+sum(q['length'] for q in legs[1:])-rem
            along=n.drive_path-ref['drive_m']
        self.progress=dict(gross_m=n.path_s-self.anchor['path_m'],drive_m=along,expected_m=expected,
                           error_m=along-expected,cross_m=cross,total_error_m=gross_error)
        if not isfinite(along-expected) or abs(along-expected)>2*n.h['dock_tolerance'] or abs(cross)>.035:
            self.fail('progress outside fixed route')
            return False
        # Fusion retains the full wheel / yaw / curvature cross-covariance.
        # Use the current pose, including buffered odometry. Never reset P at
        # nominal vertices. The uncertainty limits are operational checks,
        # not a claim of surveyed accuracy.
        sx,sy,sa=n.filter.motion_sigma()
        gap=n.field.clear(n.x,n.y)-n.h['radius']
        self.bounds=dict(path_m=along,projected_m=expected,sigma_x=sx,sigma_y=sy,
                         sigma_yaw=sa,gap_m=gap)
        if (not all(map(isfinite,(sx,sy,sa,gap))) or max(sx,sy)>=gap
                or sa>.16 or max(sx,sy)>(.05 if n.leg.get('dock') else .06)):
            self.fail('wheel uncertainty outside corridor')
            return False
        if n.leg.get('dock') and 3*max(sx,sy)>.05:
            self.fail('dock uncertainty budget exceeded')
            return False
        if n.leg.get('finish') and n.state=='square':
            line=n.field.tape[0][1]
            if (abs(cross)+sx>.055 or n.y+n.h['radius']+n.h['line_margin']+3*sy>line):
                self.fail('rear or lateral clearance uncertain')
                return False
        if n.return_anchor:
            pose,path,origin,length=n.return_anchor
            if not n.return_pivot:return False
            retraced=n.drive_path-n.return_pivot.get('drive_clock',path)
            if (tuple(n.leg['to'])!=tuple(origin) or retraced>length+.025
                    or abs(dist(n.pose[:2],pose[:2])-retraced)>.015 or gap<.035):
                self.fail('station retrace inconsistent')
                return False
        return True

    def status(self):
        if not self.anchor:return None
        return dict(anchor=self.anchor,returns=self.checks,odometry_legs=self.used,
                    loss=self.loss,bounds=self.bounds,progress=getattr(self,"progress",None),
                    reference=getattr(self,"reference",None))

