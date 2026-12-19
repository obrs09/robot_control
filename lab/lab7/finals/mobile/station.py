"""Last approach to a receiving pipe, physical contact and controlled departure."""
from math import atan2,cos,sin,hypot,radians,isfinite
from field import clamp,wrap
from recovery import rollback_plan,ZERO,unloading
from speeds import reverse

STATES=('dock_brake','dock_wait','dock_back','dock_clear','dock_space','dock_ready')
MIN_SEPARATION=.018

def needs_turn_space(n):
    # Called only for a physical contact. All three stations require the
    # same measured displacement from switch release to the settled pose.
    return n.station_contact.get('space_m',0.)<MIN_SEPARATION

def start_plan(route,name,back_cm=0.):
    """User-placed test start. Keep the entire route, including its original leg numbers."""
    if name is None:
        if back_cm!=0:raise ValueError('--back-cm requires --from A, B or C')
        return None
    if name not in ('A','B','C'):raise ValueError('Invalid station start')
    legs=route['legs']
    i=next(i+1 for i,l in enumerate(legs) if l.get('dock')==name)
    dock=legs[i-1]
    if (i+1>=len(legs) or legs[i].get('tag') or legs[i].get('dock')
            or tuple(legs[i]['to'])!=tuple(dock['origin']) or not legs[i+1].get('tag')):
        raise ValueError('Station start requires a return to the entrance and a tagged exit')
    if not isfinite(back_cm) or not 0<=back_cm<=100*route.get('station_approach_m',.30) or back_cm>=100*dock['length']:
        raise ValueError('Set --back-cm within the station approach, measured from the dock towards the entrance')
    a=dock['angle']
    x,y=dock['to']
    d=back_cm/100.
    pose=(x-d*cos(a),y-d*sin(a),a)
    return dict(station=name,back_cm=back_cm,pose=pose,leg=i+1,
                distance_m=dock['length']-d,exit_tag=legs[i+1]['tag'])

def prompt(n):
    if n.route.get('station_wait')=='enter' and n.state in ('dwell','dock_wait'):
        return f"{n.leg['dock']}-{round(n.enter*1000)}"
    return None

def released(n):
    key=prompt(n)
    if key:return getattr(n,'departure',None)==key
    return n.time-n.enter>=n.route['dwell_s'][n.leg['dock']]

def zone(n):
    span=n.route.get('station_approach_m',0.)
    if not span or not n.leg.get('dock'):return False
    rem,cross,e=n.errors()
    return (-n.h['dock_tolerance']<=rem<=span and n.travel>=n.leg['length']-span-.035
            and abs(cross)<=.055 and abs(e)<=.23 and not n.relief and not n.conflicts)

def accepts(n,odom):
    if not odom or n.state not in ('drive','settle','square','dwell') or not zone(n):return False
    return (n.mode=='station_approach' and -.005<=odom[3]<=.065
            and abs(odom[4])<=.26 and abs(n.errors()[2])<=.16
            and abs(n.errors()[1])<=.035)

def guide(n,speed,rate):
    # Drive to the same metric endpoint without any optical steering request.
    rem,cross,e=n.errors()
    n.search_sign=n.escape=n.parallel_side=0
    n.rolling_pass=n.side_shift=n.detour=n.side_peak=n.edge_hint=None
    n.mode='station_approach'
    target=clamp(atan2(-cross,max(.11,rem+.03)),.16)
    omega=clamp(2.45*wrap(target-e-.15*rate*n.turn_scale),n.speed['dock_radps'])
    n.decision=dict(action=n.mode,remaining_m=rem,cross_m=cross,station=n.leg['dock'])
    return min(speed,n.speed['dock_mps']),omega

def begin(n,side,odom):
    if side not in ('left','right','both') or not accepts(n,odom):
        return n.stop('physical bumper')
    n.tail.fail('station contact')
    n.touch_count+=1
    n.station_contact=dict(side=side,stamp=n.ir_stamp,quiet=0,clear=0,
                           hit=n.prev,plan=rollback_plan(n),backed=0.)
    n.mode='station_contact'
    n.transition('dock_brake','physical station contact')
    n.events[-1].update(side=side,errors=n.errors(),station=n.leg['dock'])
    return ZERO

def space_limit(n,r):
    # Same absolute track cap as the first phase. Keep a full timeout and
    # two additional 20 Hz command periods for braking inside that cap.
    return r['plan']['limit_m']-abs(reverse(n.h)[0])*(n.h['data_timeout']+.1)

def can_back(n):
    r=getattr(n,'station_contact',None)
    if (not r or not r['plan'] or not n.leg.get('dock') or n.time-n.enter>=1.55
            or not 0<=n.time-n.ir_stamp<=.20):return False
    if n.state=='dock_space':
        return bool(r['clear']>=3 and r.get('target') is not None
                    and r['backed']<r['target'] and r['target']<=space_limit(n,r))
    return n.state=='dock_back' and r['backed']<r['plan']['stop_m']

def leave(n):
    r=n.station_contact
    if needs_turn_space(n):
        return n.stop('insufficient measured station turn separation')
    n.return_anchor=(n.pose,n.path_s,n.leg['origin'],hypot(n.x-n.leg['origin'][0],n.y-n.leg['origin'][1]))
    n.events.append(dict(t=n.time,state=n.state,leg=n.i+1,pose=n.pose,dock=n.leg['dock'],
                    reason='contact wait complete and bumper clear',backed_m=r['backed'],
                    release_m=r.get('release_m'),space_m=r.get('space_m'),
                    waited_s=n.time-r['wait_from'],errors=n.errors()))
    n.station_contact=None
    return n.next_leg()

def departure_motion(n,odom,ds,da,cmd):
    """Check actual U-turn increments. Never rebase or discard motion."""
    x,y,_=odom[:3]
    if n.pivot_origin is None:n.pivot_origin=n.prev
    ox,oy=n.pivot_origin[:2]
    pose,start,origin,_=n.return_anchor
    wheel=hypot(x-ox,y-oy)*n.h['distance_gain']*n.distance_scale
    chord=hypot(n.x-pose[0],n.y-pose[1])
    n.pivot_peak=max(n.pivot_peak,wheel,chord)
    # A pivot is a rotation with a small rolling component. No straight
    # drive is authorized here. Detect a slide independently of total drift.
    if (cmd and cmd[0]!=0.) or abs(odom[3])>.029:
        return 'unexpected linear speed during departure'
    if abs(ds)>.00287+n.h['radius']*abs(da):
        return 'departure slide without rotation'
    if abs(chord-wheel)>.015:return 'departure odometry inconsistent'
    # Never add accumulated encoder travel to the vehicle footprint.
    # A circular in-place pivot sweeps only the change in centre position.
    # Check the measured step on every tick, including the final brake.
    margin=n.field.clear(n.x,n.y)-n.h['radius']-.035
    if (not isfinite(margin) or margin<abs(ds) or abs(n.errors()[1])>.035
            or n.relief or n.conflicts or n.range_guard or n.detour):
        return 'station pivot outside approach corridor'
    n.pivot_review=True
    n.pivot_trace=dict(at=n.time,peak_m=n.pivot_peak,drift_m=chord,
                       wheel_m=wheel,margin_m=margin,path_m=n.path_s-start)

def finish_pivot(n):
    """Start the straight retrace once, after the verified stationary U-turn."""
    pose,start,origin,length=n.return_anchor
    pivot=n.path_s-start
    drift=hypot(n.x-pose[0],n.y-pose[1])
    if (n.return_pivot is not None or not n.i or not n.route['legs'][n.i-1].get('dock')
            or n.leg.get('tag') or tuple(n.leg['to'])!=tuple(origin)
            or not 0<=pivot or n.travel>0.
            or n.pivot_peak>pivot+.00287 or abs(n.errors()[1])>.035
            or abs(n.body_rate)>.055 or abs(n.errors()[2])>radians(2.25)):
        return False
    # The global wheel path, filter, last camera fix and loop closure stay intact.
    trace=getattr(n,'pivot_trace',None)
    if (not trace or trace['at']!=n.time or trace['peak_m']!=n.pivot_peak
            or n.conflicts or n.relief or trace['margin_m']<0.):return False
    if n.pivot_review and n.pivot_peak>n.h['dock_tolerance']:
        # The incoming carpet curvature/scale are not reliable after an
        # off-centre U-turn. Preserve the measured pose and all accumulated
        # displacement. Carry the new drive into the return from rest.
        from tail import restart_motion
        while n.filter.pending:n.filter.propagate(*n.filter.pending.popleft())
        restart_motion(n,{},'re-estimate wheel response after rolling U-turn')
    distance=hypot(n.x-origin[0],n.y-origin[1])
    n.return_pivot=dict(departure=pose,start_m=start,pivot_m=pivot,drift_m=drift,
                        drive=n.pose,drive_m=n.path_s,drive_clock=n.drive_path,length_m=distance,odom=n.prev,
                        turn_m=n.turn_path,peak_m=n.pivot_peak,reviewed=n.pivot_review,rolling=n.pivot_peak>n.h['dock_tolerance'],
                        uncertainty=n.uncertainty,touches=n.touch_count)
    n.return_anchor=(n.pose,n.path_s,origin,distance)
    n.events.append(dict(t=n.time,state=n.state,leg=n.i+1,pose=n.pose,
                         reason='station return straight start',pivot=n.return_pivot))
    return True

def return_corridor(n,origin,sx,sy,sa):
    """Certify the whole directed segment, with heading error at its own range.

    Distance to a fixed obstacle is 1-Lipschitz. On each interval the
    smallest endpoint clearance minus half the step lower-bounds clearance.
    Charge heading spread at the far end of that interval, not at the
    end of the entire corridor. Keep the full planar three-sigma bound.
    """
    from math import ceil
    dx,dy=origin[0]-n.x,origin[1]-n.y
    length=hypot(dx,dy)
    if not all(map(isfinite,(length,sx,sy,sa))) or min(sx,sy,sa)<0:return None
    steps=max(1,ceil(length/.005))
    step=length/steps
    prev=n.field.clear(n.x,n.y)-n.h['radius']
    worst=None
    for i in range(1,steps+1):
        gap=n.field.clear(n.x+dx*i/steps,n.y+dy*i/steps)-n.h['radius']
        if not isfinite(gap) or not isfinite(prev):return None
        lower=min(prev,gap)-step*.5
        bound=3*(hypot(sx,sy)+step*i*sa)
        margin=lower-bound-.035
        if worst is None or margin<worst['min_margin_m']:
            worst=dict(min_margin_m=margin,at_m=step*i,interval_gap_m=lower,interval_sigma3_m=bound)
        prev=gap
    if worst['min_margin_m']>=0 or not getattr(n.field,'edges',None):
        return worst
    # A heading error changes position mostly normal to the direction
    # of travel. Project its support onto each wall's separating normal.
    # Keep the entire planar uncertainty disk, all wall endpoints and
    # a second-order rotation remainder for the forward component.
    # The midpoint normal separates the whole finite wall segment.
    # Half an interval bounds the nominal centre displacement either way.
    projected=None
    ux,uy=dx/length,dy/length
    theta=3*sa
    for i in range(steps):
        far=step*(i+1)
        x,y=n.x+ux*(i+.5)*step,n.y+uy*(i+.5)*step
        if n.field.clear(x,y)<=0:return worst
        for vert,p,lo,hi in n.field.edges:
            a,b=(x,y) if vert else (y,x)
            da,db=a-p,b-min(hi,max(lo,b))
            d=hypot(da,db)
            if not d:return worst
            nx,ny=(da/d,db/d) if vert else (db/d,da/d)
            angular=min(theta,abs(nx*uy-ny*ux)*theta+.5*theta**2)
            sigma=3*hypot(sx,sy)+far*angular
            lower=d-n.h['radius']-.5*step
            margin=lower-sigma-.035
            if projected is None or margin<projected['min_margin_m']:
                projected=dict(min_margin_m=margin,at_m=far,interval_gap_m=lower,
                        interval_sigma3_m=sigma,wall=[vert,p,lo,hi],
                        isotropic_margin_m=worst['min_margin_m'],normal=[nx,ny])
    return projected

def predict_return(n,origin):
    """Propagate wheel, heading and curvature covariance without a fictitious fix.

    Compare a no-steering rollout against the route to the junction. Charge
    the entire nominal miss as well as positional uncertainty. No sensor,
    odometer, anchor or live filter is advanced by this prediction.
    """
    from math import ceil
    from copy import copy
    f=copy(n.filter)
    f.X=n.filter.X[:]
    f.P=[row[:] for row in n.filter.P]
    for inc in n.filter.pending:f.propagate(*inc)
    dx,dy=origin[0]-n.x,origin[1]-n.y
    distance=hypot(dx,dy)
    if not 0<distance<=n.leg['length']+n.h['dock_tolerance'] or not 0<n.distance_scale:return
    count=ceil(distance/.005)
    step=distance/count
    worst=0.
    margin=float('inf')
    for j in range(count+1):
        if j:f.propagate(n.time,step/n.distance_scale,0.)
        x,y=f.X[:2]
        vx,vy=f.P[0][0],f.P[1][1]
        if not all(map(isfinite,(x,y,vx,vy))) or min(vx,vy)<0:return
        miss=hypot(x-n.x-dx*j/count,y-n.y-dy*j/count)
        bound=3*(vx+vy)**.5
        worst=max(worst,bound+miss)
        gap=n.field.clear(x,y)-n.h['radius']-.035-step*.5-bound
        if not isfinite(gap):return
        margin=min(margin,gap)
    return dict(max_error_m=worst,min_margin_m=margin,end_3sigma_m=bound,end_miss_m=miss)

def retrace(n):
    """Verify a short reverse traversal. Do not credit a new camera observation."""
    from resume import swept
    pose,path,origin,length=n.return_anchor
    rem,cross,e=n.errors()
    travel=n.drive_path-n.return_pivot['drive_clock'] if n.return_pivot and 'drive_clock' in n.return_pivot else n.path_s-path-(n.turn_path-n.return_pivot['turn_m'] if n.return_pivot else 0.)
    chord=hypot(n.x-pose[0],n.y-pose[1])
    gap=n.field.clear(n.x,n.y)-n.h['radius']
    p=n.return_pivot
    report=dict(travel_m=travel,chord_m=chord,remaining_m=rem,cross_m=cross,
                error_rad=e,gap_m=gap,global_uncertainty=n.uncertainty)
    if (not p or tuple(n.leg['to'])!=tuple(origin) or n.leg.get('tag')
            or not 0<=travel<=length+.025 or not abs(cross)<=.035 or not abs(e)<=.16
            or not abs(chord-travel)<=.015 or not gap>=.035):
        return False,report
    if n.uncertainty<=.06:return True,report
    # Short, uninterrupted straight only. Bound heading scatter with the full
    # odometry covariance, including all intermediate left/right corrections.
    # Preserve the entire departure uncertainty (including the U-turn).
    if (n.touch_count!=p['touches'] or not n.visual_lock or n.conflicts or n.relief
            or n.range_guard or n.detour or n.search_sign or not n.uncertainty<=.135
            or not length<=n.leg['length']+n.h['dock_tolerance']):
        return False,report
    sx,sy,sa=n.filter.motion_sigma()
    spread=3*(hypot(sx,sy)+hypot(rem,cross)*sa)
    budget=p['uncertainty']+.015*travel+.004*abs(wrap(n.yaw-pose[2]))
    x,y,_=p['odom']
    raw=hypot(n.prev[0]-x,n.prev[1]-y)*n.h['distance_gain']*n.distance_scale
    lane=swept(n,*origin)
    report.update(projected_3sigma_m=spread,straight_budget_m=budget,swept_gap_m=lane,odom_m=raw)
    corridor=return_corridor(n,origin,sx,sy,sa)
    report['corridor']=corridor
    ok=(all(map(isfinite,(spread,budget,lane))) and p['uncertainty']<.06
        and corridor is not None and corridor['min_margin_m']>=0
        and abs(chord+rem-length)<=.015 and abs(raw-travel)<=.015)
    if not ok or max(spread,budget)<=.06:return ok,report
    # The scalar sum assumes every error is collinear. Before rejecting a
    # straight return, use the joint covariance and recheck the entire path.
    prediction=predict_return(n,origin)
    report['prediction']=prediction
    return bool(prediction and prediction['max_error_m']<=.06
                and prediction['min_margin_m']>=0),report

# A short return has no forward landmark. These checks only authorize the
# stationary bend or a stationary observation, never unverified forward travel.
def exit_leg(n):
    if not n.return_anchor or not n.return_pivot or n.i+1>=len(n.route['legs']):return
    nxt=n.route['legs'][n.i+1]
    if (not nxt.get('tag') or n.leg.get('tag') or n.leg.get('dock') or n.leg.get('finish')
            or tuple(n.leg['to'])!=tuple(n.return_anchor[2])
            or abs(abs(wrap(nxt['angle']-n.angle))-radians(90))>1.e-6
            or n.relief or n.conflicts or n.range_guard or n.return_pivot['touches']!=n.touch_count):
        return
    return nxt

def bend_plan(n,v,stopped=False):
    from resume import swept
    rem,cross,e=n.errors()
    tol=n.h['dock_tolerance']
    # A front search may already be turning into a visible branch.
    # Hand off the rotation only. A fresh fix and corridor check are
    # mandatory before moving along the new heading.
    searching=bool(n.search_sign and 0<rem<n.h['radius'] and abs(v)<.012)
    if not searching and (abs(rem)>tol or hypot(rem,cross)>tol):return
    nxt=exit_leg(n)
    if not nxt:return
    turn=wrap(nxt['angle']-n.angle)
    if (e*turn<0 and abs(e)>.16) or abs(e)>abs(turn):return
    if searching:
        if n.search_sign*turn<=0 or e*turn<=0 or abs(cross)>.035:return
        reach=2*n.h['radius']
        # Can connect to the outgoing centreline without exceeding the
        # established joining cone. Pose and target stay unchanged.
        if abs(atan2(rem,reach))>.23:return
    elif not stopped and n.path_s-n.last_support<=1.15:
        # No return verifier conflict. Continue normal waypoint braking.
        return
    if not stopped and not (e*turn>0 and abs(e)>.055 or n.search_sign*turn>0
                            or n.escape*turn>0 or n.mode==('escape_left' if turn>0 else 'escape_right')):
        return
    coast=0. if stopped else .145*max(0.,v)
    if not searching and hypot(rem-coast*cos(e),cross+coast*sin(e))>tol:return
    p=n.return_pivot
    path=n.drive_path-p['drive_clock'] if 'drive_clock' in p else n.path_s-p['drive_m']-(n.turn_path-p['turn_m'])
    chord=hypot(n.x-p['drive'][0],n.y-p['drive'][1])
    raw=hypot(n.prev[0]-p['odom'][0],n.prev[1]-p['odom'][1])*n.h['distance_gain']*n.distance_scale
    if (not 0<=path<=p['length_m']+.025 or abs(path-chord)>.015 or abs(path-raw)>.015
            or abs(chord+rem-p['length_m'])>.015 or n.uncertainty>.135):return
    # At a vertex check the stopped disc and the outgoing corridor. Heading
    # already spent on the turn is not an error on the preceding straight.
    sx,sy,sa=n.filter.motion_sigma()
    bound=3*hypot(sx,sy)
    if n.uncertainty>.06 and (not n.visual_lock or not bound<=.06):return
    x,y=nxt['origin']
    gap=swept(n,x+.20*cos(nxt['angle']),y+.20*sin(nxt['angle']))
    if not gap>=.035+(bound if n.uncertainty>.06 else n.uncertainty):return
    return dict(turn_rad=turn,tag=nxt['tag'],searching=searching,remaining_m=rem,cross_m=cross,coast_m=coast,
                gap_m=gap,position_3sigma_m=bound,path_m=path,chord_m=chord,at=n.path_s)

def bend(n,v):
    plan=bend_plan(n,v)
    if not plan:return False
    n.return_bend=plan
    n.decision=dict(action='station_exit',**plan)
    return True

def complete_bend(n):
    plan=bend_plan(n,0.,True)
    if (not plan or abs(n.body_rate)>.055 or n.path_s-n.return_bend['at']>.018):
        n.return_bend=None
        return n.replan('recheck station turn after braking','path')
    out=n.next_leg()
    if plan['searching']:n.join_plan=plan
    n.events[-1].update(reason='station turn verified at rest',station_exit=plan)
    return out

def recover_return(n,detail):
    """Use the next visible panel without claiming the junction was reached."""
    from math import atan2
    nxt=exit_leg(n)
    rem,cross,e=n.errors()
    def reject(reason):
        if n.state=='replan' and n.retry.get('return_check'):
            n.decision.update(action='return not verified',cause=reason,retrace=detail)
            return ZERO
        out=n.replan(reason,'path')
        n.retry['return_check']=True
        n.events[-1]['retrace']=detail
        return out
    if n.i and n.route['legs'][n.i-1].get('dock')=='A':
        # The exit marker is not an observation target on the spur.
        # If the wheels no longer certify the return, do not pivot mid-lane.
        if (nxt and not n.view_used and not n.search_sign and not n.detour
                and .16<abs(e)<.95 and abs(cross)<=.035 and detail['gap_m']>=.035
                and 0<rem and abs(detail['travel_m']-detail['chord_m'])<=.015
                and abs(detail['chord_m']+rem-n.return_pivot['length_m'])<=.015):
            n.view_used=True
            return n.replan('realign with station return before junction','turn')
        return reject('A return not verified by wheels and corridor')
    if (not nxt or n.view_used or not n.visual_lock or n.uncertainty>.135
            or not 0<rem<=2*n.h['radius'] or abs(cross)>.035 or abs(e)>.16
            or n.detour or n.search_sign or detail['gap_m']<.035
            or abs(detail['travel_m']-detail['chord_m'])>.015
            or abs(detail['chord_m']+rem-n.return_pivot['length_m'])>.015):
        return reject('station return lacks a verified viewing pose')
    key=nxt['tag']
    x,y=n.field.tags[key][:2]
    dx,dy=x-n.x,y-n.y
    d=hypot(dx,dy)
    if not .37<d<3.8 or n.field.ray(n.x,n.y,dx/d,dy/d)<d-.003:
        return reject('next landmark occluded from station return')
    n.view_used=True
    n.retry=None
    n.return_view=dict(tag=key,angle=atan2(dy,dx),start=n.prev,views=[],at=n.path_s,
                       before=n.pose,started=n.time)
    n.search_sign=n.escape=n.parallel_side=0
    n.rolling_pass=n.side_shift=n.side_peak=n.edge_hint=None
    out=n.transition('look_brake','stop translation to sight exit panel')
    n.events[-1].update(tag=key,retrace=detail)
    return out

def pivot_clear(n,sx,sy):
    # Upper bound on uncertainty projected on the separating line of
    # each finite wall. Does not assume uncorrelated x/y error.
    if not all(map(isfinite,(sx,sy))) or n.field.clear(n.x,n.y)<=0:return False
    for vert,p,lo,hi in n.field.edges:
        a,b=(n.x,n.y) if vert else (n.y,n.x)
        u,v=abs(a-p),abs(b-min(hi,max(lo,b)))
        d=hypot(u,v)
        if d<=n.h['radius']+.035:return False
        x,y=(u,v) if vert else (v,u)
        if d-n.h['radius']-.035<3*(x*sx+y*sy)/d:return False
    return True

def check_C_entry(n):
    """Take an independent panel view only at the confirmed C junction."""
    entry=(n.leg.get('tag')=='5' and not n.leg.get('finish') and n.leg_fixes<3
           and n.i+1<len(n.route['legs']) and n.route['legs'][n.i+1].get('dock')=='C')
    ref=getattr(n.tail,'reference',None)
    leaving=(ref and ref['tag']=='2' and n.return_anchor and n.i and
             n.route['legs'][n.i-1].get('dock')=='C' and not n.return_bend)
    if not (entry or leaving) or n.return_view or n.view_used or not n.tail.available(n):return
    rem,cross,e=n.errors()
    if (hypot(rem,cross)>n.h['dock_tolerance'] or abs(n.body_rate)>.055
            or n.conflicts or n.range_guard or n.relief or n.touch_count!=n.tail.anchor.get('touches',0)):
        return n.replan('unverified C junction before alternate observation','path')
    sx,sy,sa=n.filter.motion_sigma()
    # When the long-range projection already exceeds the corridor budget,
    # use the closer surveyed panel. Repeat at the same vertex after C.
    key='2' if leaving or 3*max(sx,sy)>.06 else '3'
    tx,ty=n.field.tags[key][:2]
    dx,dy=tx-n.x,ty-n.y
    d=hypot(dx,dy)
    if (not .37<d<3.8 or n.field.ray(n.x,n.y,dx/d,dy/d)<d-.003
            or not pivot_clear(n,sx,sy)):
        return n.replan('no clear C junction view of Tag '+key,'path')
    n.view_used=True
    n.return_view=dict(tag=key,angle=atan2(dy,dx),start=n.prev,views=[],at=n.path_s,
                       before=n.pose,started=n.time,junction=True,leaving=bool(leaving))
    return n.transition('look_turn','stationary C junction, verify Tag '+key+(' on return' if leaving else ' before entry'))

def review_view(n,reason):
    """Cancel an optional sighting, without granting a fix or a waypoint."""
    r=n.return_view
    r['views'].clear()
    r.pop('candidate',None)
    r['interrupted']=n.state
    r['interrupted_at']=n.prev[:3]
    n.retry=None
    return n.transition('look_review',reason)

def observe_return(n,obs,odom,ds,da):
    """One sighting attempt. Keep the wheel frame, target and original leg."""
    from math import atan2
    from copy import deepcopy
    r=n.return_view
    x,y,a,v,w=odom
    shift=hypot(x-r['start'][0],y-r['start'][1])*n.h['distance_gain']*n.distance_scale
    quiet=abs(v)<.012 and abs(w)<.055 and abs(ds)<.001 and abs(da)<.003
    if not quiet:n.still=n.time
    n.map_gap=n.field.clear(n.x,n.y)-n.h['radius']
    n.decision=dict(action=n.state,tag=r['tag'],frames=len(r['views']),drift_m=shift)
    if 'brake_m' in r:n.decision['brake_m']=r['brake_m']
    if n.state=='look_review':
        # Brake first. Recheck the present footprint; no waypoint, pose or
        # wheel history is reset. A measured runaway remains a hard fault.
        ox,oy,_=r['interrupted_at']
        if hypot(x-ox,y-oy)*n.distance_scale*n.h['distance_gain']>.018:
            return n.stop('uncommanded motion during view braking')
        if not quiet or n.time-max(n.enter,n.still)<.32:
            if n.time-n.enter>1.5:return n.stop('landmark braking not confirmed')
            return ZERO
        sx,sy,_=n.filter.motion_sigma()
        if n.relief or n.conflicts:return ZERO
        if (r['interrupted']=='look_fix' and shift<=.018 and n.map_gap>=.035
                and abs(wrap(n.yaw-r['angle']))<=radians(2.25)):
            # Permit fresh images even when there is no room to pivot.
            # Preserve the measured rotation origin and all position gates.
            r['started']=n.time
            return n.transition('look_fix','resume stationary landmark acquisition')
        if not pivot_clear(n,sx,sy):return ZERO
        if not r.get('junction'):
            # Resume the original leg through its ordinary alignment and
            # retrace checks, never translate on the discarded view.
            n.return_view=None
            n.progress_time=n.time
            return n.transition('turn','cancel sighting and reface station return')
        # At C retain the original station gate. Reacquire at rest only,
        # with no further rotation if travel interrupted the observation.
        if (hypot(*n.errors()[:2])<=n.h['dock_tolerance'] and
                abs(wrap(n.yaw-r['angle']))<=radians(2.25)):
            r.update(start=tuple(odom[:3]),started=n.time)
            return n.transition('look_fix','retry stationary C observation')
        return ZERO
    if shift>.018 or n.map_gap<.035 or n.time-r['started']>36.:
        return review_view(n,'review landmark recovery displacement')
    if n.state=='look_brake':
        if n.time-n.enter>1.5:return n.stop('landmark braking not confirmed')
        if quiet and n.time-max(n.enter,n.still)>.32:
            # Braking has passed its own displacement/time limits above.
            # Check sight line and clearance at rest before measuring pivot
            # displacement from that point. Never reset the total deadline.
            tx,ty=n.field.tags[r['tag']][:2]
            dx,dy=tx-n.x,ty-n.y
            d=hypot(dx,dy)
            if (not .37<d<3.8 or n.field.ray(n.x,n.y,dx/d,dy/d)<d-.003
                    or n.map_gap<.035+.018 or abs(n.errors()[1])>.035):
                return review_view(n,'station sight line changed during braking')
            r.update(brake_m=shift,start=tuple(odom[:3]),angle=atan2(dy,dx))
            out=n.transition('look_turn','face visible exit landmark')
            n.events[-1].update(brake_m=shift,pivot_start=r['start'])
            return out
        return ZERO
    if n.state in ('look_turn','look_back'):
        target=r['angle'] if n.state=='look_turn' else n.angle
        if abs(v)>.012 or abs(ds)>.001:n.settle=None
        return n.align(wrap(n.yaw-target),w)
    if n.state!='look_fix':return n.stop('invalid landmark recovery state')
    if n.time-n.enter>8.:
        return review_view(n,'C junction needs fresh Tag '+r['tag'] if r.get('junction') else 'exit landmark not verified from return')
    if not quiet:
        r['views'].clear()
        return ZERO
    if r['views']:r['candidate'].advance(n.time,ds/n.distance_scale,da/n.turn_scale)
    if not obs:return ZERO
    key,u,b,age=obs
    stamp=n.time-age
    views=r['views']
    if (key!=r['tag'] or not all(map(isfinite,(u,b,age))) or not .37<u<3.8
            or not 0<=age<=.38 or stamp<max(n.enter,n.still)+.32
            or views and stamp-views[-1][0]<.105):return ZERO
    tx,ty=n.field.tags[key][:2]
    dr=hypot(tx-n.x,ty-n.y)-hypot(u,b)
    db=wrap(atan2(ty-n.y,tx-n.x)-n.yaw-atan2(b,u))
    n.tag_residual=dict(tag=key,range_error_m=dr,bearing_error_rad=db,age_s=age)
    if abs(dr)>.075 or abs(db)>.075:
        views.clear()
        n.vision='landmark residual rejected'
        return ZERO
    # Filter a separate hypothesis at the real exposure times. Disagreement
    # discards it, and cannot alter the live pose, support or wheel history.
    if not views:
        ref=getattr(n.tail,'reverse_filter',None) if r.get('junction') and key=='3' else None
        r['candidate']=deepcopy(ref or n.filter)
    f=r['candidate']
    if not f.observe(stamp,key,u,b):
        views.clear()
        return ZERO
    views.append((stamp,dr,db))
    if len(views)<4 or stamp-views[0][0]<.45:return ZERO
    if max(v[1] for v in views)-min(v[1] for v in views)>.085 or max(v[2] for v in views)-min(v[2] for v in views)>.065:
        views.clear()
        return ZERO
    fx,fy,fa=f.pose()
    sx,sy,sa=f.motion_sigma()
    if (not all(map(isfinite,(fx,fy,fa,sx,sy,sa))) or hypot(fx-n.x,fy-n.y)>.035
            or abs(wrap(fa-n.yaw))>.075 or n.field.clear(fx,fy)<n.h['radius']+.035
            or 3*max(sx,sy)>.06 or sa>.16):
        views.clear()
        return ZERO
    if r.get('junction'):
        x0,y0=n.leg['to']
        if 3*max(sx,sy)>.05:return ZERO
        if key=='2' and len(views)<7:return ZERO
        if r.get('leaving'):
            ox,oy=n.tail.origin[0]
            if hypot(fx-ox,fy-oy)>n.h['dock_tolerance']:return ZERO
        if (hypot(fx-x0,fy-y0)>n.h['dock_tolerance']
                or hypot(*n.errors()[:2])>n.h['dock_tolerance']):
            views.clear()
            return ZERO
        # This is a separate junction reference, not a route Tag 5 fix.
        # Keep the conservative forward-only support clock and wheel history.
        n.filter=f
        n.x,n.y,n.yaw=fx,fy,fa
        n.distance_scale,n.turn_scale=f.X[3:5]
        n.used+=len(views)
        n.uncertainty=max(.012,3*max(sx,sy))
        first=getattr(n.tail,'reference',None)
        n.tail.reference=dict(tag=key,at_m=n.path_s,drive_m=n.drive_path,leg=n.i+1,
                views=len(views),pose=n.pose,sigma=[sx,sy,sa],first=first,
                incoming_progress=getattr(n.tail,'progress',None))
        n.events.append(dict(t=n.time,leg=n.i+1,state=n.state,pose=n.pose,
                             reason='C junction verified using Tag '+key,reference=n.tail.reference))
        n.return_view=None
        return n.next_leg()
    n.filter=f
    n.used+=len(views)
    n.last_support=n.path_s
    n.uncertainty=max(.012,3*max(sx,sy))
    n.vision='exit landmark verified'
    n.sensor_history.clear()
    out=n.transition('look_back','fresh exit observations, finish existing return')
    n.events[-1].update(tag=key,views=list(views),sigma=[sx,sy,sa],filter_pose=[fx,fy,fa])
    return out

def advance(n,side,odom,ds,da):
    r=n.station_contact
    x,y,a,v,w=odom
    elapsed=n.time-n.enter
    quiet=abs(v)<.012 and abs(w)<.055 and abs(ds)<.001 and abs(da)<.003
    if n.time-n.ir_stamp>.20:return n.stop('stale bumper during station contact')
    if not quiet:r['quiet']=0
    if side:r['clear']=0
    if n.ir_stamp>r['stamp']:
        r['stamp']=n.ir_stamp
        if quiet:r['quiet']+=1
        if not side:r['clear']+=1
    n.decision=dict(action=n.state,station=n.leg['dock'],contact=side,backed_m=r['backed'],
                    released_frames=r['clear'],wait='Enter' if prompt(n) else n.route['dwell_s'][n.leg['dock']])
    if n.state=='dock_brake':
        if elapsed>1.5 or hypot(x-r['hit'][0],y-r['hit'][1])>.018:
            return n.stop('station braking not confirmed')
        if r['quiet']>=3 and elapsed>=.32:
            # Save the contiguous rear track before its time window expires.
            # No wheel motion is allowed during the loading interval.
            r.update(origin=(x,y,a),wait_from=n.time,plan=rollback_plan(n))
            n.transition('dock_wait','stationary after contact, loading')
            n.events[-1].update(wait='Enter' if prompt(n) else n.route['dwell_s'][n.leg['dock']],errors=n.errors())
        return ZERO
    u,b,heading=r['origin']
    if n.state=='dock_wait':
        if not quiet or hypot(x-u,y-b)>.006 or abs(wrap(a-heading))>.035:
            return n.stop('motion during contact wait')
        if not released(n):return ZERO
        # Every physical station contact requires measured separation.
        # A released switch alone can never advance the route.
        if not side and r['clear']<3:return ZERO
        plan=r['plan']
        if not plan or abs(wrap(a-heading))>.01 or hypot(x-u,y-b)>.001:
            n.decision['waiting_for']='no verified rear track'
            return ZERO
        # Retrace only the last straight centimetres on a supervised course.
        # There is no rear sensor. Do not rotate against a pressed switch.
        if min(n.field.clear(n.x-d*cos(n.yaw),n.y-d*sin(n.yaw)) for d in
               (0.,plan['limit_m']/2,plan['limit_m']))<n.h['radius']+.035:
            n.decision['waiting_for']='rear track clearance'
            return ZERO
        if not side:
            # A spring release at rest creates no measured separation. Use
            # the same path, displacement checks and brake reserve as after
            # unloading a held switch. Never count drift during loading.
            r.update(release_m=0.,release_projection=(u-x)*cos(heading)+(b-y)*sin(heading),quiet=0)
            out=n.transition('dock_clear','station bumper released during wait, verify reverse before turn')
            n.events[-1].update(side=r['side'],plan=plan,backed_m=r['backed'])
            return out
        r.update(held=side,quiet=0)
        return n.transition('dock_back','unload held bumper on verified track')
    along=(u-x)*cos(heading)+(b-y)*sin(heading)
    r['backed']+=max(0.,-ds)
    if (abs(wrap(a-heading))>.10 or abs((x-u)*sin(heading)-(y-b)*cos(heading))>.005
            or along<-.003 or max(along,r['backed'])>r['plan']['limit_m'] or v>.015 or v<-.06):
        return n.stop('station rollback outside recorded path')
    if n.state=='dock_back':
        if not side:
            r['quiet']=0
            r['release_m']=r['backed']
            r['release_projection']=along
            return n.transition('dock_clear','brake after bumper release')
        if (not unloading(r['held'],side) or not can_back(n) or along>=r['plan']['stop_m'] or
                r['backed']>=.012 or (elapsed>.55 and along<.003)):
            return n.stop('station bumper did not release')
        if r['held']!=side:
            n.events.append(dict(t=n.time,leg=n.i+1,state=n.state,pose=n.pose,
                         reason='one held switch released',previous=r['held'],held=side,backed_m=r['backed']))
            r['held']=side
        return reverse(n.h)
    if side or elapsed>1.5:return n.stop('station release not confirmed')
    # All phases share the original origin, track and brake reserve.
    # Both cumulative motion and displacement from release must agree.
    gain=n.h['distance_gain']*n.distance_scale
    r['space_m']=min(r['backed']-r['release_m'],(along-r['release_projection'])*gain)
    n.decision.update(space_m=r['space_m'],target_m=r.get('target'))
    if n.state=='dock_space':
        if (elapsed>.55 and r['backed']-r['space_start']<.003):
            return n.stop('station clearance reverse stalled')
        if max(r['backed'],along*gain)>=r['target']:
            r['quiet']=0
            return n.transition('dock_ready','brake before station turn')
        if not can_back(n):return n.stop('station clearance not authorized')
        return reverse(n.h)
    if r['quiet']>=3 and r['clear']>=3 and elapsed>=.32:
        if n.state=='dock_clear' and needs_turn_space(n):
            # The brake command point is earlier than the settled position.
            # Never spend the brake reserve or credit predicted movement.
            # Check the physical limit here and measured separation in leave().
            target=min(space_limit(n,r),r['release_m']+.020)
            if (target<=max(r['backed'],along*gain) or r['plan']['limit_m']-r['release_m']<MIN_SEPARATION
                    or abs(wrap(a-heading))>.035 or abs(r['backed']-along*gain)>.003):
                return n.stop('insufficient verified track for station turn')
            r.update(target=target,space_start=r['backed'],quiet=0)
            out=n.transition('dock_space','increase separation on verified station approach')
            n.events[-1].update(plan=r['plan'],release_m=r['release_m'],backed_m=r['backed'],target_m=target)
            return out
        return leave(n)
    return ZERO

