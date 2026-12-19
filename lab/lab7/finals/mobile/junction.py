"""Route-only junction qualification. No motion or pose writes."""
from math import atan2,cos,hypot,pi,radians,sin
from field import wrap


def assess(n,z,flags,velocity,*,after_brake=False):
    # z and flags are log metadata only.
    rem,cross,e=n.errors()
    u=n.uncertainty
    report=dict(remaining_m=rem,cross_m=cross,incoming_yaw_rad=e,uncertainty=u,
                support_m=n.path_s-n.last_support,fixes=n.leg_fixes,signals=list(z),flags=list(flags))
    def reject(code):
        report.update(action='unavailable',reason=code)
        return report
    if n.i+1>=len(n.route['legs']) or n.leg.get('dock') or n.leg.get('finish'):
        return reject('not a transit vertex')
    nxt=n.route['legs'][n.i+1]
    delta=wrap(nxt['angle']-n.angle)
    report.update(turn_rad=delta,next_tag=nxt.get('tag'))
    if abs(abs(delta)-pi/2)>1.e-6:
        return reject('not a right-angle bend')
    if n.leg_fixes<3 or u>.042 or n.path_s-n.last_support>.65:
        return reject('insufficient position support')
    if n.conflicts and not n.range_guard:
        return reject('unresolved landmark conflict')
    if n.range_guard:
        start,budget,_=n.range_guard
        if abs(n.path_s-start-budget)>.025 or abs(e)>.12 or abs(cross)>.035 or abs(rem)>.018:
            return reject('guarded approach not complete')
    # Check the disc at the current and predicted stopped pose. Once stationary,
    # use the actual position and retain all errors for the outgoing controller.
    travel=0. if after_brake else .145*max(0.,velocity)
    coast=travel*cos(e)
    miss=hypot(rem-coast,cross+travel*sin(e))
    report.update(coast_m=coast,predicted_offset_m=miss,at_path_m=n.path_s)
    if hypot(rem,cross)>n.h['dock_tolerance'] or miss>n.h['dock_tolerance']:
        return reject('outside junction footprint')
    # A turn already under way is measured against the outgoing segment.
    # Opposite-direction departures must still satisfy the incoming yaw gate.
    merge=abs(e)>.16 or (not after_brake and abs(rem-coast)>.005)
    if after_brake and n.corner_plan:
        merge=merge or n.corner_plan.get('merge',False)
    rotate_in=False
    if abs(e)>.16 and (delta*e<0 or abs(e)>abs(delta)):
        # Only recover a measured overshoot of an already approved brake.
        # This authorizes zero-translation rotation, never leg advancement.
        plan=n.corner_plan or {}
        before=plan.get('incoming_yaw_rad',0.)
        rate=plan.get('brake_rate_rad_s',0.)
        slip=wrap(e-before)
        rotate_in=bool(after_brake and not n.range_guard and not n.detour and
                       n.state in ('settle','corner_entry') and plan.get('action') in ('pivot','inspect')
                       and delta==plan.get('turn_rad') and e*delta<0 and abs(before)<=.16
                       and abs(e)<abs(delta) and abs(slip)<abs(delta)
                       and n.path_s-plan['at_path_m']<=.018)
        if not rotate_in:
            return reject('yaw outside turn sector')
        report.update(brake_yaw_drift=slip,brake_rate_rad_s=rate)
    if merge and (nxt.get('finish') or nxt['length']<.20):
        return reject('no exit baseline')
    # Bound uncertainty on a blind spur before committing to the pivot.
    if merge and nxt.get('dock'):
        length=nxt['length']
        if (not n.approach_checked or n.checking_spur or
                u+.015*2*length+.004*1.5*pi>.058 or n.path_s-n.last_support+length>.83):
            return reject('insufficient blind spur support')
    elif merge and not nxt.get('tag'):
        return reject('no exit landmark')
    length=min(nxt['length'],.20)
    dx,dy=length*cos(nxt['angle']),length*sin(nxt['angle'])
    tx,ty=n.leg['to']
    ax,ay=tx+dx-n.x,ty+dy-n.y
    if abs(wrap(atan2(ay,ax)-nxt['angle']))>.16:
        return reject('exit centreline not reachable')
    margin=min(n.field.clear(n.x+x*k/10,n.y+y*k/10)
               for x,y in ((dx,dy),(ax,ay)) for k in range(11))-n.h['radius']
    report.update(exit_margin_m=margin,merge=merge)
    if margin<.018+u:
        return reject('insufficient swept clearance')
    if rotate_in:
        report.update(action='rotate_in',reason='brake drift, translation forbidden')
        return report
    if after_brake:
        report.update(action='turn',reason='stationary position verified')
        return report
    inspect=bool(merge or n.range_guard or abs(e)>.055)
    report.update(inspect_exit=inspect,action='inspect' if inspect else 'pivot',reason='qualified bend')
    return report


def dock_link(n):
    """Plan a direct approach to a dock from the open part of a bend.
    Never change the robot pose, endpoint or required final heading.
    """
    if (n.i+1>=len(n.route['legs']) or not n.leg.get('tag') or n.range_guard
            or n.conflicts or n.checking_spur or n.detour or n.leg_fixes<3
            or not n.visual_lock or n.uncertainty>.042 or n.front_target>=.37):
        return None
    nxt=n.route['legs'][n.i+1]
    if not nxt.get('dock') or nxt.get('tag'):
        return None
    rem,cross,e=n.errors()
    turn=wrap(nxt['angle']-n.angle)
    if (abs(abs(turn)-pi/2)>1.e-6 or not 0.<rem<n.h['radius']
            or abs(cross)>.035 or abs(e)>.16):
        return None
    tx,ty=nxt['to']
    length=hypot(tx-n.x,ty-n.y)
    bearing=atan2(ty-n.y,tx-n.x)
    rotation=wrap(bearing-n.yaw)
    if (rotation*turn<=0 or abs(rotation)>abs(turn)+.16
            or n.path_s-n.last_support+length>.83
            or n.uncertainty+.015*(length+nxt['length'])+.004*1.5*pi>.058):
        return None
    # Distance to a wall changes at most one metre per metre of travel.
    # Subtract half the sample spacing to cover the whole swept disc.
    count=int(length/.005)+1
    gap=min(n.field.clear(n.x+(tx-n.x)*i/count,n.y+(ty-n.y)*i/count)
            for i in range(count+1))-n.h['radius']-length/(2*count)
    if gap<.018+n.uncertainty:
        return None
    return dict(action='dock_link',inspect_exit=True,turn_rad=turn,
                bearing=bearing,remaining_m=rem,cross_m=cross,exit_margin_m=gap,
                at_path_m=n.path_s,station=nxt['dock'],approach_length=length)
