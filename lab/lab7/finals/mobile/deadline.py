"""Fail-silent deadline interlock and bounded post-brake localization check."""

ZERO=(0.,0.)

def eligible(n):
    return (n is not None and n.state=='drive' and n.mode=='track'
            and n.leg.get('tag') and not n.leg.get('dock') and not n.leg.get('finish')
            and not (n.relief or n.detour or n.conflicts or n.range_guard or n.return_anchor
                     or n.search_sign or n.rolling_pass or n.escape)
            and n.leg_fixes>=3 and n.visual_lock and n.errors()[0]>2*n.h['radius']
            and abs(n.errors()[2])<.16 and abs(n.errors()[1])<.035)

def review(n,event,odom,stamp,tag,flags,ds,da):
    """Odometry was integrated by tick. No motion or tag credit until stationary."""
    t=n.time
    if not eligible(n) or not stamp:return n.stop('watchdog outside supported straight')
    r=getattr(n,'deadline_review',None)
    if r is None:
        # Reopen the active tag's range and optical yaw uncertainty.
        # After the missing samples, a static innovation must not rewrite
        # wheel scale or curvature through old cross-correlations.
        from visual import Fusion
        f=n.filter
        prior=Fusion(n.pose,n.field,n.h,n.distance_scale)
        for i in (6,7+int(n.leg['tag'])):
            if i==6 and f.fixed_yaw:continue
            for j in range(len(f.X)):
                if j!=i:f.P[i][j]=f.P[j][i]=0.
            f.P[i][i]=max(f.P[i][i],prior.P[i][i])
        n.obs.clear()
        n.stationary_views.clear()
        n.sensor_history.clear()
        n.deadline_review=r=dict(start=t,leg=n.i,fixes=n.leg_fixes,still=None,
                                 stamp=stamp,ir=n.ir_stamp,pairs=0,coast=0.,angle=0.)
        n.events.append(dict(t=t,leg=n.i+1,state=n.state,pose=n.pose,
                             reason='watchdog brake, verify fresh observations',detail=dict(event)))
    r['coast']+=abs(ds)
    r['angle']+=abs(da)
    if (t-r['start']>8. or r['coast']>.055 or r['angle']>.16 or n.i!=r['leg']
            or n.field.clear(n.x,n.y)<n.h['radius']+.035):
        return n.stop('unverified motion after watchdog')
    quiet=abs(odom[3])<.012 and abs(odom[4])<.055 and abs(ds)<.001 and abs(da)<.003
    if not quiet:
        r.update(still=None,pairs=0,fixes=n.leg_fixes,stamp=stamp,ir=n.ir_stamp)
        n.still=t
        n.obs.clear()
        if t-r['start']>1.:return n.stop('watchdog braking not confirmed')
    elif stamp>r['stamp'] and n.ir_stamp>r['ir']:
        if r['still'] is None:r['still']=t
        r.update(stamp=stamp,ir=n.ir_stamp,pairs=r['pairs']+1)
    if (quiet and r['still'] is not None and tag and 0<=tag[3]<=.38
            and t-tag[3]>=r['still']):
        n.tag_update(tag)
        if n.state!='drive' or n.conflicts:return n.stop('watchdog landmark conflict')
    fresh=n.leg_fixes-r['fixes']
    n.decision=dict(action='watchdog_check',pairs=r['pairs'],fixes=fresh,coast_m=r['coast'])
    if (quiet and r['still'] is not None and t-r['still']>=.32 and r['pairs']>=3 and fresh>0
            and not any(flags[2:4]) and n.uncertainty<=.042 and eligible(n)):
        n.progress_time=t
        n.best=n.errors()[0]
        n.deadline_review=None
        n.decision['action']='watchdog_verified'
        n.events.append(dict(t=t,leg=n.i+1,state=n.state,pose=n.pose,
                             reason='watchdog stationary and tag verified',detail=dict(n.decision)))
    return ZERO

