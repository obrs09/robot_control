"""Bounded escape for a low speed, one-sided touch on a recently driven path."""
from math import cos,sin,pi,radians,hypot,isfinite
from collections import deque
from field import wrap,clamp

ZERO=(0.,0.)
from speeds import reverse
BACK=reverse({})  # compatibility with archived field tests

def unloading(previous,current):
    """An already held switch may open. No newly closed switch is allowed."""
    return (previous in ('both','left','right') and
            (current is None or current==previous or
             previous=='both' and current in ('left','right')))

class TouchInput:
    """Retain a short press across two ROS callbacks in one control period."""
    def __init__(self):
        self.down=None
        self.pending=None
        self.frames=deque(maxlen=5)
        self.speed_proof=None

    def odometry(self,stamp,frame,odom,cmd):
        if (not stamp or not all(map(isfinite,odom)) or
                self.frames and (self.frames[-1][0]>=stamp or frame!=self.frames[-1][1])):
            self.frames.clear()
        if stamp and all(map(isfinite,odom)):
            self.frames.append((stamp,frame,tuple(odom),tuple(cmd)))

    def measured_crawl(self,odom):
        # This exception resolves one quantized twist observation only.
        # Require four consecutive, independently timestamped displacements
        # under the original crawl limit, including the interval of impact.
        f=list(self.frames)
        if len(f)!=5 or f[-1][2]!=tuple(odom):return
        vs=[];ts=[];tw=[]
        for a,b in zip(f,f[1:]):
            dt=(b[0]-a[0])*1.e-9
            x,y,h=a[2][:3]
            u,v,heading,speed,spin=b[2]
            if not (.05<=dt<=.15 and 0.<a[3][0]<=.04001 and 0.<b[3][0]<=.04001
                    and 0.<=speed<=.080 and abs(spin)<=.38 and abs(wrap(heading-h))<=.38*dt
                    and (u-x)*cos(h)+(v-y)*sin(h)>=0.):return
            vs.append(hypot(u-x,v-y)/dt);ts.append(dt);tw.append(speed)
        mean=sum(v*t for v,t in zip(tw,ts))/sum(ts)
        if sum(ts)>=.30 and max(vs)<=.065 and mean<=.065:
            return dict(segment_mps=vs,mean_twist_mps=mean,span_s=sum(ts),twist_at_contact_mps=odom[3])

    def update(self,side,fresh,lease,nav,odom,odom_age):
        first=side and self.down is None
        if side and nav.leg.get('dock') and nav.route.get('station_approach_m'):
            import station
            if not fresh or odom_age>.18 or not odom or side not in ('left','right','both'):
                lease.halt('physical bumper')
            elif nav.state in station.STATES:
                if nav.state in ('dock_clear','dock_space','dock_ready') or (nav.state=='dock_back' and
                        (not unloading(self.down,side) or not unloading(nav.station_contact['held'],side))):
                    lease.halt('repeat station contact')
            elif self.pending and station.accepts(nav,odom):
                pass
            elif first and station.accepts(nav,odom) and 0<=lease.output[0]<=.04001 and abs(lease.output[1])<=.18:
                lease.send(ZERO)
                self.pending=side
            else:
                lease.halt('physical bumper')
            if fresh:self.down=side
            return bool(first)
        if not side and fresh and self.down and nav.state=='dock_back':
            lease.send(ZERO)
        if side:
            if (not fresh or odom_age>.18 or side not in ('left','right') or
                    (first and (self.pending or nav.state!='drive' or nav.relief is not None))
                    or (not first and side!=self.down) or not odom):
                lease.halt('physical bumper')
            elif first:
                speed=lease.output[0]
                lease.send(ZERO)
                self.speed_proof=None
                if .065<odom[3]<=.080 and 0.<speed<=.04001:
                    self.speed_proof=self.measured_crawl(odom)
                if not 0.<speed<=.04001 or not (-.005<=odom[3]<=.065 or self.speed_proof):
                    lease.halt('physical bumper')
                else:
                    self.pending=side
                    if self.speed_proof:self.speed_proof['side']=side
            elif nav.state not in ('relief_brake','relief_back') and not self.pending:
                lease.halt('physical bumper')
        if fresh:
            self.down=side
        return bool(first)

    def take_speed_proof(self):
        q,self.speed_proof=self.speed_proof,None
        return q

    def take(self):
        q=self.pending or self.down
        self.pending=None
        return q

def verified_track(n):
    # Stop at the first bend. Only the contiguous straight portion behind
    # the current centre can support a straight rollback.

    x,y,a=n.prev
    last=0.
    for t,u,v,b in reversed(n.trail):
        if n.time-t>2.4:
            break
        d=(x-u)*cos(a)+(y-v)*sin(a)
        cross=-(x-u)*sin(a)+(y-v)*cos(a)
        if d<last-.003 or abs(cross)>.006 or abs(wrap(a-b))>.20:
            break
        last=max(last,d)
        if last>=.045:break
    return last

def rollback_plan(n):
    # Retain the original 9 mm reserve behind the absolute travel limit.
    # On a bend, shorten the request as well as the maximum. Allow a full
    # data-timeout interval of coast at the interlocked reverse speed.
    track=verified_track(n)
    limit=min(.036,track-.009)
    stop=min(.022,limit-abs(reverse(n.h)[0])*n.h['data_timeout'])
    if stop<=.006:return None
    return dict(track_m=track,limit_m=limit,stop_m=stop)

def trail(n):
    return rollback_plan(n) is not None

def begin(n,side,odom,speed_proof=None):
    sign=1 if side=='right' else -1
    rem,cross,e=n.errors()
    if (side not in ('left','right') or n.state!='drive' or n.relief or
            n.range_guard or n.detour or n.blind_entry is not None or
            n.leg.get('dock') or n.leg.get('finish') or n.conflicts or
            n.leg_fixes<3 or rem<.22 or abs(e)>.32 or n.travel<.10 or
            n.uncertainty>.042 or n.path_s-n.last_support>.65 or
            n.path_s-n.last_relief<.35 or not (-.005<=odom[3]<=.065 or
                speed_proof and speed_proof['side']==side and odom[3]==speed_proof['twist_at_contact_mps']
                and .065<odom[3]<=.080)):
        return n.stop('physical bumper')
    if not trail(n) or n.touch_count>=2:
        return n.stop('unverified reverse path or repeat contact')
    n.touch_count+=1
    n.relief=dict(side=side,sign=sign,contact=True,start=n.time,
                  backed=0.,released=False,stamp=n.ir_stamp,quiet=0)
    # A preceding optical manoeuvre cannot resume after a physical hit.
    n.rolling_pass=n.side_shift=n.side_peak=None
    n.search_sign=n.escape=n.parallel_side=0
    n.decision=None
    n.transition('relief_brake','single bumper')
    n.events[-1].update(side=side,contact=True,speed_evidence=speed_proof)
    return ZERO

def contacted_face(n):
    # Match only an interior point of a straight, continuous map wall.
    # A switch does not establish the location of an opposite wall.
    # A centreline test that caps each ray at one diameter cannot
    # recognize contact: the far ray is then the lane width minus a radius.
    # Check parallelism and the measured map span over the whole exit.
    for side in (-1,1):
        dx,dy=-side*n.s,side*n.c
        here=n.field.ray(n.x,n.y,dx,dy)
        for t in (-.045,.10,.20,.25):
            there=n.field.ray(n.x+t*n.c,n.y+t*n.s,dx,dy)
            if abs(there-here)>1.e-5:
                return None
    sign=n.relief['sign']
    dx,dy=-sign*n.s,sign*n.c  # away from the pressed side
    radius=n.h['radius']
    for i,(vert,p,lo,hi) in enumerate(n.field.edges):
        normal=dx if vert else dy
        if abs(normal)<.999:continue
        u,v=(n.x,n.y) if vert else (n.y,n.x)
        gap=normal*(u-p)-radius
        if (lo+radius+.045<v<hi-radius-.045 and -n.uncertainty<=gap<.012
                and dx*cos(n.yaw)+dy*sin(n.yaw)<0.):
            return dict(index=i,normal=normal,initial_gap=gap)
    return None

def clearance(n,heading,distance):
    face=n.relief.get('face')
    if not face:
        return clear_arc(n,heading,distance)
    # An existing contact can be cleared only by increasing separation.
    # The affected face must be the sole exception. Never waive a corner,
    # the opposite wall or any other segment, including the second end wall.
    idx=face['index']
    vert,p,lo,hi=n.field.edges[idx]
    normal=face['normal']
    now=normal*((n.x if vert else n.y)-p)-n.h['radius']
    if now>=.012:
        n.relief['face']=None
        return clear_arc(n,heading,distance)
    if normal*(cos(heading) if vert else sin(heading))<=0. or now<face['initial_gap']-.002:
        return -1.
    reserve=1.
    for k in range(6):
        x=n.x+distance*k/5*cos(heading)
        y=n.y+distance*k/5*sin(heading)
        if not lo+n.h['radius']<(y if vert else x)<hi-n.h['radius']:
            return -1.
        for j,(vertical,c,start,end) in enumerate(n.field.edges):
            if j==idx:continue
            a,b=(x,y) if vertical else (y,x)
            reserve=min(reserve,hypot(a-c,max(0.,start-b,b-end))-n.h['radius'])
    return reserve

def clear_arc(n,heading,distance):
    return min(n.field.clear(n.x+distance*k/5*cos(heading),
                             n.y+distance*k/5*sin(heading)) for k in range(6))-n.h['radius']

def advance(n,side,odom,ds,da,raw,flags):
    r=n.relief
    sign=r['sign']
    v,w=odom[3:]
    age=n.time-n.enter
    side_now=side is not None
    if side_now and (side!=r['side'] or r['released']
                     or n.state not in ('relief_brake','relief_back')):
        return n.stop('repeat or changed bumper contact')
    if not side_now:
        r['released']=True
    if n.time-n.ir_stamp>.20:return n.stop('stale bumper during recovery')
    if n.time-r['start']>16. or n.uncertainty>.05:
        if r['released'] and n.state in ('relief_turn','relief_check','relief_forward'):
            return n.replan('escape needs fresh support','vision')
        return n.stop('recovery timeout or stale evidence')
    still=abs(v)<.012 and abs(w)<.055 and abs(ds)<.001 and abs(da)<.003
    fresh=n.ir_stamp>r['stamp']
    if fresh:
        r['stamp']=n.ir_stamp
        r['quiet']=r['quiet']+1 if still else 0
    if not still:
        r['quiet']=0
    n.decision=dict(action=n.state,side=r['side'],contact=side_now,backed_m=r['backed'])
    if n.state=='relief_brake':
        if age>1. or (side_now and age>.75):
            return n.stop('bumper braking not confirmed')
        if r['quiet']<2:
            return ZERO
        r['face']=contacted_face(n)
        n.decision['contact_face']=r['face']
        plan=rollback_plan(n)
        if not plan or clearance(n,n.yaw+pi,plan['limit_m'])<.012:
            return n.stop('no verified rollback')
        r.update(origin=n.prev,quiet=0,**plan)
        out=n.transition('relief_back','retrace recent odometry')
        n.events[-1].update(contact_face=r['face'],rollback=plan)
        return out
    if n.state in ('relief_back','relief_release'):
        x,y,a=r['origin']
        u,vv,b=n.prev
        along=(x-u)*cos(a)+(y-vv)*sin(a)
        r['backed']+=max(0.,-ds)
        if (abs(wrap(a-b))>.10 or abs((x-u)*sin(a)-(y-vv)*cos(a))>.005
                or along<-.003 or r['backed']>r['limit_m'] or along>r['limit_m'] or v>.015 or v<-.06):
            return n.stop('rollback beyond recorded track')
        if n.state=='relief_back':
            if along>.001:
                r.setdefault('moving_since',n.time)
            moving=n.time-r.get('moving_since',n.time)
            if (side_now and (moving>.65 or r['backed']>=.012)) or age>1.55 or (age>.55 and along<.003):
                return n.stop('bumper held or no reverse motion')
            if along>=r['stop_m'] or r['backed']>=min(.024,r['stop_m']+.002):
                r['quiet']=0
                return n.transition('relief_release','brake after rollback')
            return reverse(n.h)
        if age>1. or side_now:
            return n.stop('bumper release not confirmed')
        if r['quiet']<3:
            return ZERO
        return turn(n)
    if n.state=='relief_turn':
        if n.spin_travel>.012:
            return n.stop('translation during escape pivot')
        return n.align(wrap(n.yaw-r['target']),w)
    if n.state=='relief_check':
        if age>1.2 or abs(wrap(n.yaw-r['target']))>.055:
            return n.replan('escape direction not confirmed')
        if r['quiet']<3:
            return ZERO
        if clearance(n,n.yaw,.044)<.012:
            return n.replan('escape footprint blocked')
        n.obs.clear()
        r.update(view_from=n.time,view_fixes=n.leg_fixes)
        if 'wheel_origin' not in r:
            r.update(wheel_origin=n.wheel_run,forward_from=n.errors()[0],forward_start=n.time)
        r['lateral_origin']=n.lateral_odom
        # Avoid returning to the line before the body has passed the edge.
        # Set a local parallel path within the available map clearance.
        room=n.field.ray(n.x,n.y,-sign*n.s,sign*n.c)-n.h['radius']-.012
        r['offset']=min(.045,max(0.,room-.003))
        return n.transition('relief_forward','verified escape arc')
    if n.state!='relief_forward':
        return n.stop('unknown recovery state')
    rem,cross,e=n.errors()
    gap=clearance(n,n.yaw,.010)
    advanced=n.wheel_run-r['wheel_origin']
    duration=n.time-r['forward_start']
    n.decision.update(advanced_m=advanced,preview_gap_m=gap,cross_m=cross,
                      fixes=n.leg_fixes-r['view_fixes'],elapsed_s=duration)
    for unsafe,cause in ((duration>10.,'duration'),(gap<.012,'footprint'),
                         (abs(e)>.85,'heading'),(abs(cross)>.099,'cross track'),
                         (n.path_s-n.last_support>1.15,'unsupported')):
        if unsafe:
            return n.replan('escape path lost: '+cause)
    if (duration>1. and advanced<.006) or (duration>3. and advanced<.025):
        return n.replan('no escape progress')
    if advanced>=min(.20,r['forward_from']-.08):
        n.last_relief=n.path_s
        n.relief=None
        n.escape=n.parallel_side=0
        n.side_shift=None
        n.edge_hint=None
        n.sensor_history.clear()
        n.trail.clear()
        n.progress_time=n.time
        n.best=n.errors()[0]
        return n.transition('drive','escape complete')
    # Brake yaw ahead of the parallel path. Do not reacquire the old
    # centreline until a radius plus the rollback distance is behind us.
    left=r['offset']-sign*(n.lateral_odom-r['lateral_origin'])
    target=sign*min(abs(wrap(r['target']-n.angle)),max(0.,left/.024))
    omega=clamp(3.*wrap(target-e-.18*w),min(n.speed['avoid_radps'],n.h['max_w']))
    n.decision.update(advanced_m=advanced,remaining_lateral_m=left,target_rad=target)
    # Only steering can read the light sensors. The physical response,
    # reverse interlock and path supervision above have no IR thresholds.
    z=[max(0.,(x-b)/g)/u for x,b,g,u in zip(raw,n.h['ir_baseline'],n.h['ir_gain'],n.ratios)]
    if any(flags[2:4]) or max(z[2:4])>66:
        return n.seek_opening(z,flags,max(z[:2])/58,max(z[4:])/58)
    n.search_sign=0
    if flags[1]!=flags[4]:
        away=1 if flags[4] else -1
        target=away*max(.06,away*target)
        omega=clamp(3.*wrap(target-e-.18*w),min(n.speed['avoid_radps'],n.h['max_w']))
    if abs(e)>=.12 and sign*e>sign*target+.10:
        return 0.,-sign*max(n.h['turn_floor'],abs(omega))
    return n.speed['contact_forward_mps'],omega

def sign_ok(n,angle,sign):
    return 0.<sign*wrap(angle-n.angle)<.85

def turn(n):
    r=n.relief
    # A physical touch is the sole entry to this recovery. Evaluate a
    # continuum of departure angles within the existing swept-disc margin.
    sign=r['sign']
    tol=radians(2.25)
    def admissible(delta):
        heading=wrap(n.yaw+sign*delta)
        return (sign_ok(n,heading,sign) and clearance(n,heading,.044)>=.012)
    if admissible(.50):
        delta=.50
    else:
        lo=max(tol,sign*wrap(n.angle-n.yaw)+tol)+1.e-6
        hi=min(.50,.85-sign*wrap(n.yaw-n.angle)-tol)
        if lo>=hi or not admissible(lo):
            return n.replan('no verified departure after contact')
        for _ in range(15):
            mid=(lo+hi)/2
            if admissible(mid):
                lo=mid
            else:
                hi=mid
        delta=lo
    r['target']=wrap(n.yaw+sign*delta)
    n.spin_travel=0.
    n.reset_alignment()
    return n.transition('relief_turn','rotate away from contact')
