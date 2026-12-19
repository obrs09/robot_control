"""Nonterminal navigation recovery. Never grant a waypoint, tag vote or pose.
Only the normal arrival checks can complete a stop or an untagged junction.
"""
from math import atan2,cos,sin,pi,hypot,ceil,radians
from field import wrap,clamp

ZERO=(0.,0.)


def swept(n,tx,ty):
    """Lower bound for clearance along a straight connector, including endpoints."""
    dx,dy=tx-n.x,ty-n.y
    length=hypot(dx,dy)
    count=max(1,ceil(length/.005))
    return min(n.field.clear(n.x+dx*i/count,n.y+dy*i/count)
               for i in range(count+1))-n.h['radius']-length/(2*count)


def corridor(n,leg):
    """Look into the actual exit, retaining the measured cross-track error."""
    a=leg['angle']
    c,s=cos(a),sin(a)
    x,y=leg['origin']
    along=(n.x-x)*c+(n.y-y)*s
    lateral=-(n.x-x)*s+(n.y-y)*c
    reach=2*n.h['radius']
    if (abs(along)>.035 or abs(lateral)>.099 or leg['length']<2*reach
            or abs(atan2(lateral,reach))>.23):return
    tx,ty=x+(along+reach)*c,y+(along+reach)*s
    # Check the whole captured area, including the inside corner, not only
    # the ray through the middle of the branch. Account for initial coast.
    gap=swept(n,tx,ty)
    gap=min(gap,swept(n,n.x+.5*reach*c,n.y+.5*reach*s))
    if gap<.018+n.uncertainty:
        # At an offset turn, projecting the old lateral error for a radius
        # can clip the inside corner. Measure the diagonal back to centre
        # instead. This requires a separate point approach after a fresh fix.
        centre=swept(n,tx,ty)
        if centre<.018+n.uncertainty:return
        return dict(exit_gap_m=centre,along_m=along,cross_m=lateral,
                    join_xy=[tx,ty],centre_first=True)
    return dict(exit_gap_m=gap,along_m=along,cross_m=lateral,join_xy=[tx,ty])


def transfer(n,v,w):
    """A search pivot already rotating toward a known tagged corridor can
    become its planned turn. No translation until the outgoing tag confirms.
    """
    if (not n.search_sign or n.state!='drive' or n.i+1>=len(n.route['legs'])
            or n.range_guard or n.conflicts or n.detour or n.relief or n.corner_plan
            or not n.leg.get('tag') or n.leg.get('dock') or n.leg.get('finish')
            or not n.visual_lock or n.leg_fixes<3 or n.uncertainty>.042
            or n.path_s-n.last_support>.65 or abs(v)>.012 or w*n.search_sign<=.055):
        return
    nxt=n.route['legs'][n.i+1]
    if not nxt.get('tag') or nxt.get('dock') or nxt.get('finish'):return
    rem,cross,e=n.errors()
    turn=wrap(nxt['angle']-n.angle)
    if (abs(abs(turn)-pi/2)>1e-6 or n.search_sign*turn<=0 or
            not 0<e/turn<1 or not 0<rem<n.h['radius'] or abs(cross)>.035):return
    plan=corridor(n,nxt)
    if not plan:return
    plan.update(action='route_turn',incoming=n.i+1,tag=nxt['tag'],at=n.path_s,
                turn_rad=turn,remaining_m=rem,incoming_error=e)
    n.next_leg()
    n.join_plan=plan
    n.events[-1].update(reason='search joined planned turn',decision=plan)
    n.decision=plan
    return n.align(n.errors()[2],w)


def request(n,reason,kind='path'):
    if n.state=='view_turn':kind='vision'
    if n.relief:
        if not n.relief.get('released') or n.state not in ('relief_release','relief_turn','relief_check','relief_forward'):
            return n.stop('bumper release not confirmed')
        n.last_relief=n.path_s
        n.trail.clear()
        n.relief=None
        kind='vision'
    if n.state=='replan':
        # Contradictory observations restart the evidence window, not the run.
        n.retry['fixes']=n.leg_fixes
        n.obs.clear()
        n.exit_views.clear()
        n.stationary_views.clear()
        n.retry.update(reason=reason,kind=kind)
        n.reason=reason
        n.events.append(dict(t=n.time,leg=n.i+1,state=n.state,pose=n.pose,
                             reason=reason,retry=dict(n.retry),repeated=True))
        return ZERO
    n.retry=dict(source=n.state,kind=kind,fixes=n.leg_fixes,at=n.path_s,reason=reason)
    n.obs.clear()
    if n.state=='inspect_exit' and n.exit_scan is not None:n.exit_scan.clear()
    n.exit_views.clear()
    n.stationary_views.clear()
    n.search_sign=n.escape=n.parallel_side=0
    n.detour=n.rolling_pass=n.side_shift=None
    n.sensor_history.clear()
    if getattr(n,'closing',None):n.closing.clear()
    if n.range_guard:
        n.range_guard=None
        n.retry['kind']='vision'
    n.transition('replan',reason)
    n.events[-1].update(retry=dict(n.retry),errors=n.errors())
    return ZERO


def resume(n,state):
    n.best=100.
    n.progress_time=n.time
    n.retry=None
    return n.transition(state,'navigation resumed')


def view_clear(n):
    # One diameter at most, measured cumulatively. A retry cannot replenish it.
    p=n.view_run
    left=p['limit']-(n.path_s-p['at'])
    rem,cross,e=n.errors()
    sx,sy,sa=n.filter.motion_sigma()
    margin=.018+max(n.uncertainty,3*(hypot(sx,sy)+left*sa))
    return (left>n.speed['visual_check_mps']*n.h['data_timeout'] and rem>left+n.h['radius']
            and abs(cross)<.035 and abs(e)<.12 and not n.conflicts
            and n.uncertainty<=.035 and n.path_s-n.last_support<.85
            and swept(n,n.x+left*cos(n.yaw),n.y+left*sin(n.yaw))>=margin
            and swept(n,n.x+left*n.c,n.y+left*n.s)>=margin)


def moving_view(n):
    # Only a previously observed panel and a verified perpendicular inbound
    # landmark and calibrated motion. Never extend this to a blind station exit,
    # a contradictory measurement, or an early turn before the vertex.
    if (not n.loop_anchor or not n.panels or n.view_run or n.join_plan
            or not any(key==n.leg.get('tag') and abs(wrap(a-n.angle))<1.e-6
                       for key,a in getattr(n,'observed_panels',()))
            or hypot(n.x-n.leg['origin'][0],n.y-n.leg['origin'][1])>n.h['dock_tolerance']
            or n.reacquiring or n.pivot_reference or n.leg_fixes or not n.visual_lock
            or n.last_exposure is not None or n.travel>.005 or n.path_s-n.last_support>.45
            or n.leg.get('dock') or n.leg.get('finish') or n.range_guard or n.conflicts):
        return False
    n.view_run=dict(at=n.path_s,limit=2*n.h['radius'],incoming=n.loop_anchor[-1])
    if not view_clear(n):
        n.view_run=None
        return False
    return True


def advance(n,z,flags,v,w):
    r=n.retry
    t=n.time
    rem,cross,e=n.errors()
    n.decision=dict(action='replan',source=r['source'],cause=r['reason'],kind=r['kind'],
                    new_fixes=n.leg_fixes-r['fixes'])
    if abs(v)>.012 or abs(w)>.055 or t-max(n.enter,n.still)<.32:return ZERO
    if n.return_view:
        import station
        return station.review_view(n,'station landmark recovery interrupted')
    # A failed pivot cannot enter drive through the generic recovery path.
    if n.return_anchor and not getattr(n,'return_pivot',None):
        if r['kind']!='turn' or n.conflicts:return n.stop('departure verification incomplete')
        return resume(n,'turn')
    if r['kind']=='vision' and not n.leg.get('tag') and not n.tail.available(n):
        return n.stop('no supported observation on this leg: '+r['reason'])
    if n.conflicts or n.uncertainty>.135:return ZERO
    if r.get('return_check'):
        # Do not announce a restart unless the very same check used by
        # drive now passes, or braking has revealed a safe landmark view.
        import station
        ok,detail=station.retrace(n)
        if not ok:return station.recover_return(n,detail)
        return resume(n,'drive')
    if r['kind']=='vision':
        # Votes come through the same exposure-time filter as a normal drive.
        if n.leg.get('tag') and n.leg_fixes<=r['fixes']:
            # The normal image gate rejects views more than .21 rad off-axis.
            # Reface the visible landmark without releasing forward control.
            if abs(e)>.21 and n.field.clear(n.x,n.y)>n.h['radius']+n.uncertainty:
                n.transition('view_turn','face route for fresh evidence')
                return ZERO
            if r['reason']=='junction exit tag not confirmed' and moving_view(n):
                out=resume(n,'drive')
                n.events[-1].update(reason='move to obtain a fresh view',view=dict(n.view_run))
                return out
            return ZERO
        n.refresh_at=None
        n.checking_spur=False
        n.start_hold=None
        if r['source']=='observe':return resume(n,'observe')
        if r['source']=='confirm':return resume(n,'settle')
    if r['kind']=='turn' and r['source']=='join_turn':return point_plan(n)
    if r['kind']=='turn':
        if n.field.clear(n.x,n.y)<=n.h['radius']:return ZERO
        return resume(n,'square' if r['source']=='square' else 'turn')
    if r['source']=='inspect_exit' and n.exit_scan is not None:
        if abs(cross)>n.h['dock_tolerance']:return point_plan(n)
        return resume(n,'turn')
    if getattr(n,'join_plan',None) and not corridor(n,n.leg):return ZERO
    if n.corner_plan:
        n.corner_plan=n.corner_origin=None
    # The exact original targets and arrival checks stay in force. A small
    # two-dimensional station or endpoint miss needs a point approach.
    if (n.leg.get('dock') or n.leg.get('finish')) and rem<=n.h['dock_tolerance']:
        if hypot(rem,cross)<=n.h['dock_tolerance']:
            return resume(n,'square')
        return point_plan(n)
    if rem< -n.h['dock_tolerance'] or abs(cross)>.099 or (rem<=.005 and abs(cross)>.035):
        return point_plan(n)
    if abs(e)>.12:
        if n.field.clear(n.x,n.y)<=n.h['radius']:return ZERO
        return resume(n,'turn')
    return resume(n,'drive')


def point_plan(n):
    rem,cross,e=n.errors()
    # Rejoin ahead, or make a measured correction to the original stop.
    ahead=min(max(0.,rem),2*n.h['radius'])
    x,y=n.leg['to']
    if rem>ahead:
        x-=(rem-ahead)*n.c
        y-=(rem-ahead)*n.s
    if (n.uncertainty>.05 or n.path_s-n.last_support>.85 and not n.tail.available(n)
            or swept(n,x,y)<n.uncertainty+.018):return ZERO
    n.retry.update(goal=(x,y),at=n.path_s,length=hypot(x-n.x,y-n.y))
    n.spin_travel=0.
    n.reset_alignment()
    return n.transition('join_turn','face measured correction')


def correct(n,z,flags,v,w):
    r=n.retry
    x,y=r['goal']
    d=hypot(x-n.x,y-n.y)
    err=wrap(n.yaw-atan2(y-n.y,x-n.x))
    n.decision=dict(action=n.state,goal=[x,y],remaining_m=d,error_rad=err)
    if (n.path_s-r['at']>r['length']+.018 or n.uncertainty>.05 or
            swept(n,x,y)<n.uncertainty+.018 or n.conflicts or
            n.path_s-n.last_support>.85 and not n.tail.available(n)):
        return request(n,'correction requires fresh support','vision')
    if d<=max(.005,.145*max(0.,v)):
        return resume(n,'turn')
    if n.state=='join_turn':
        return n.align(err,w)
    if (abs(err)>.32 or any(flags[2:4]) or max(z[2:4])>66 or
            n.time-n.enter>3.4+r['length']/.022):
        return request(n,'recheck correction path')
    rate=-2.45*err
    if any(flags[:2]) or z[0]>=58 or z[1]>38:rate=min(rate,-.20)
    if any(flags[4:]) or z[5]>=58 or z[4]>38:
        if any(flags[:2]) or z[0]>=58 or z[1]>38:return request(n,'recheck side clearance')
        rate=max(rate,.20)
    return n.speed['correction_mps'],clamp(rate,min(n.speed['avoid_radps'],n.h['max_w']))

