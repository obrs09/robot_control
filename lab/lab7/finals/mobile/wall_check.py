"""Geometric parallel-wall experiment. No clock-based clearing of contact or light."""
from math import cos,sin,radians,exp
from collections import deque
from snapshots import load
from field import ROOT,wrap
from visual import Fusion
import json

def wall(side,deg,delay,estimate=0.,gain=1.):
    n,_=load('physical43')
    sign=1 if side=='right' else -1
    radius=n.h['radius']
    # Centre in contact with the map wall. Positive estimate shifts inward.
    a=-sign*radians(deg)
    x,y=-.92,1.25-sign*(.252-radius)
    n.x,n.y,n.yaw=x,y+sign*estimate,a
    n.filter=Fusion(n.pose,n.field,n.h,1.)
    n.filter.count=4
    n.turn_scale=n.distance_scale=1.
    n.prev=(x,y,a)
    n.trail.clear()
    for j in range(34,-1,-1):
        ds=j*.002
        n.trail.append((n.time-.05*j,x-ds*cos(a),y-ds*sin(a),a))
    t=n.time+.05
    v,w=.04,0.
    cmd=n.tick(t,[x,y,a,v,w],n.h['ir_baseline'],touch=side)
    phases=[n.state]
    escape_angle=None
    q=deque([(.04,0.)]*delay)
    start=x
    resumed=None
    back=0.
    released=False
    rehit=False
    worst=0.
    clear=lambda: min(y-.998,1.502-y)-radius
    for j in range(1,401):
        if n.state=='fault':break
        q.append(cmd)
        u,b=q.popleft()
        if not u and abs(b)<.116:b=0.
        v+=.61*(u-v)
        w+=.58*(b-w)
        ds=v*.05
        back+=max(0.,-ds)
        x+=ds*cos(a+w*.025)
        y+=ds*sin(a+w*.025)
        a=wrap(a+w*.05)
        gap=clear()
        worst=min(worst,gap)
        if gap<0. and released:rehit=True
        if j%2:
            stamp=t+j*.05
            odom=[x,y,a,v,w]
            ir=[]
            bits=[]
            for k,deg_offset in enumerate(n.h['ir_angles']):
                ray=a+radians(deg_offset)
                d=n.field.ray(x,y,cos(ray),sin(ray))
                scale=gain if (k>=4 if sign>0 else k<=1) else 1.
                value=min(4000,int(1380*scale*exp(-max(0.,d-radius)/.0195)))
                ir.append(value+n.h['ir_baseline'][k])
                bits.append(value>(260,125,92,92,125,260)[k])
            touch=side if gap<=0. else None
            if not touch:released=True
        cmd=n.tick(t+j*.05,odom,ir,bits,ir_stamp=stamp,touch=touch)
        if phases[-1]!=n.state:phases.append(n.state)
        if n.state=='relief_turn' and escape_angle is None:
            escape_angle=wrap(n.relief['target']-n.yaw)
        if n.state=='drive':
            if resumed is None:resumed=x
            if x-resumed>=.05:break
    return dict(side=side,angle=deg,delay=delay,initial_error=estimate,gain=gain,phases=phases,
                escape_angle_rad=escape_angle,reverse_m=back,progress=x-start,clearance=clear(),rehit=rehit,worst_gap=worst,
                reason=n.reason,success=bool(resumed is not None and x-resumed>=.05 and not rehit
                        and n.state=='drive' and clear()>0 and back<=.036))

if __name__=='__main__':
    from collections import Counter
    rows=[wall(s,a,k,err,g) for s in ('right','left') for a in (4,9,15) for k in (1,2,3,4)
          for err in (-.001,0.,.008) for g in (.65,1.5)]
    print(sum(r['success'] for r in rows),len(rows),Counter(r['reason'] for r in rows))
    print(next((r for r in rows if not r['success']),rows[0]))
    (ROOT/'reports/wall420.json').write_text(json.dumps(rows,indent=2),encoding='utf8')
    raise SystemExit(int(not all(r['success'] for r in rows)))

