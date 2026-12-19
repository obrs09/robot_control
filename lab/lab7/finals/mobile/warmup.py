"""Pre-run survey alignment. The only command published before GO is zero."""
from math import atan2, hypot, isfinite, radians
from field import wrap
from safety import check
from navigation import camera_observation, ZERO

def standby(nav,lease,data,node,jobs,interrupted,clock,spin,age,record):
    """Consume the normal stationary prefix once. Freeze its control clock at
    the drive transition. Keep sensor, graph, e-stop and SSH clocks live."""
    h=nav.h
    base=tuple(data['odom'][:3])
    frames=data['of']
    t0=next_tick=clock()
    recent=None
    reference=None
    ready=False
    announced=False
    record('warmup',mode='survey',expected_tag=nav.wanted_tag())
    while True:
        spin(min(next_tick,clock()+.025) if not ready else clock()+.015)
        now=clock()
        graph=(node.count_publishers(h['cmd'])==1 and node.count_subscribers(h['cmd'])>0
               and node.count_publishers(h['odom'])==1 and node.count_publishers(h['bumper'])==1
               and node.count_publishers('/camera/image_rect') and node.count_publishers('/detections'))
        reason=check(h,now,lease.beat,data['ot'],data['bt'],graph,lease.reason)
        if reason or interrupted or any(p.poll() is not None for p in jobs):
            raise RuntimeError(reason or 'pre-start interrupted or sensor process exited')
        x,y,a,v,w=data['odom']
        if (not all(map(isfinite,data['odom'])) or now-data['camera']>1.2 or data['of']!=frames
                or abs(v)>.012 or abs(w)>.055 or hypot(x-base[0],y-base[1])>.006
                or abs(wrap(a-base[2]))>.035):
            raise RuntimeError('camera stale or robot moved while waiting at X')
        lease.send(ZERO)
        if lease.reason:raise RuntimeError(lease.reason)
        if not ready and now<next_tick:continue
        obs=data['tag']
        data['tag']=None
        tag=camera_observation(h,obs[0],obs[1],age(obs[2])) if obs else None
        if tag and tag[0]==nav.wanted_tag() and -.03<=tag[3]<=.38 and .37<tag[1]<3.8:
            point=(hypot(tag[1],tag[2]),atan2(tag[2],tag[1]))
            if not ready or reference is None or (abs(point[0]-reference[0])<.085 and abs(wrap(point[1]-reference[1]))<.065):
                recent=now-tag[3]
                if not ready:reference=point
            elif ready:
                recent=None
        if not ready:
            t=now-t0
            cmd=nav.tick(t,data['odom'],data['raw'],data['flags'],False,tag,
                         ir_stamp=data['bt']-t0,odom_stamp_ns=data['os'],odom_frames=frames,previous_cmd=ZERO)
            record('warm_sample',False,control_s=t,odom=data['odom'],ir=data['raw'],flags=data['flags'],
                   ir_stamp=data['bt']-t0,odom_stamp_ns=data['os'],odom_frames=frames,
                   tag=tag,state=nav.state,leg=1,cmd=ZERO)
            for ev in nav.events:record('warm_transition',False,**ev)
            nav.events.clear()
            if cmd!=ZERO or nav.state not in ('observe','turn','drive'):
                raise RuntimeError(nav.reason or 'pre-start requires realignment at X')
            # A physical turn belongs after GO. Normal stationary alignment
            # (including its settle interval) can complete before GO.
            ready=nav.state=='drive' or (nav.state=='turn' and abs(nav.errors()[2])>radians(2.25))
            next_tick=now+.05
        if not ready:continue
        fresh=recent is not None and now-recent<=1.2 and not nav.conflicts
        if lease.go.is_set():
            if announced and fresh and not lease.reason:
                lease.armed.clear()
                record('go',warm_control_s=nav.time,held_s=now-t0-nav.time,tag_age_s=now-recent)
                return nav.time
            lease.go.clear()
            lease.armed.clear()
            announced=False
            record('go_rejected',reason='start tag stale or inconsistent; wait for a new prompt')
        if fresh and not announced:
            lease.armed.set()
            announced=True
            print('MOBILE_WAIT_FOR_GO',flush=True)
