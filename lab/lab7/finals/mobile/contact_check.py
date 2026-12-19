"""Recorded prefix, a counterfactual contact injection, then independent motion."""
import json,math
from copy import deepcopy
from collections import deque
from field import ROOT,setup,wrap
from navigation import Navigator
from survey import configure
from straight import load_start
from replay import compare
from recovery import ZERO

path=ROOT/'evidence/contact43'
def seeds():
    from snapshots import load,step
    n,x=load('contact43')
    cmd=step(n,x)
    assert n.state=='drive' and cmd[0]>0 and cmd[1]>0
    x['branch_cmd']=cmd
    return (n,x),load('physical43')

def run(seed,delay,angle=65,force=None,dy=0.):
    n,x=deepcopy(seed)
    hit=x['event']=='contact'
    od=x['odom'][:]
    if hit:
        n.tick(n.time+.05,od,x['raw'],x['flags'],touch='right')
        assert n.state=='relief_brake',n.reason
    # A fixed low edge intersects the bumper's height, below the IR beams.
    # The visible side walls still generate IR via the field rays.
    px,py,a=n.pose
    # Vary true lateral placement independently of the recorded estimate.
    py=1.25+dy
    radius=n.h['radius']
    cx=px+radius*math.cos(a-math.radians(angle))+(0. if hit else .054)
    cy=py+radius*math.sin(a-math.radians(angle))
    q=deque([(.04,0.)]*delay)
    cmd=ZERO if hit else x['branch_cmd']
    v,w=od[3:]
    t=n.time
    back=0.
    phases=[]
    rehit=False
    pressed=hit
    released=not hit
    min_gap=1.
    resume_at=None if hit else px+.20
    origin_x=px
    for j in range(1,361):
        q.append(cmd)
        u,b=q.popleft()
        if abs(b)<.116 and not u:b=0.
        if force=='stuck' and u<0:u=0.
        v+=.61*(u-v)
        w+=.58*(b-w)
        da=w*.05
        ds=v*.05
        px+=ds*math.cos(a+da/2)
        py+=ds*math.sin(a+da/2)
        a=wrap(a+da)
        back+=max(0.,-ds)
        od=[od[0]+ds*math.cos(od[2]+da/2),od[1]+ds*math.sin(od[2]+da/2),wrap(od[2]+da),v,w]
        gap=math.hypot(px-cx,py-cy)-radius
        min_gap=min(min_gap,gap)
        if gap<0 and released:rehit=True
        if j%2==1:
            bits=[]
            ir=[]
            for k,deg in enumerate(n.h['ir_angles']):
                theta=a+math.radians(deg)
                d=n.field.ray(px,py,math.cos(theta),math.sin(theta))
                val=int(1380*math.exp(-max(0.,d-radius)/.0195))
                ir.append(val+n.h['ir_baseline'][k])
                bits.append(val>(260,125,92,92,125,260)[k])
            if force=='reflection':
                ir[0]=500
                bits[0]=True
            pressed=gap<=0. or force=='held'
            if not pressed:released=True
            stamp=t+j*.05
            obs=od
        cmd=n.tick(t+j*.05,obs,ir,bits,ir_stamp=stamp,touch='right' if pressed else None)
        if not phases or phases[-1]!=n.state:phases.append(n.state)
        if n.state=='fault':
            break
        if n.state=='drive':
            if resume_at is None:resume_at=px
            if px-resume_at>=.05:break
    return dict(progress_m=px-origin_x,dy=dy,contact=hit,delay=delay,angle=angle,force=force,phases=phases,
                reverse_m=back,rehit=rehit,min_gap_m=min_gap,reason=n.reason,
                success=n.state=='drive' and not rehit and back<.036 and resume_at is not None and px-resume_at>=.05)

if __name__=='__main__':
    pre,touch=seeds()
    rows=[run(start,d,ang) for start in (pre,touch) for d in (1,2,3,4) for ang in (55,65,75)]
    faults=[run(touch,2,65,case) for case in ('held','stuck')]
    report=dict(light_only=run(touch,2,75,'reflection'),replay=compare(path/'robot.jsonl'),cases=rows,unsafe=faults)
    (ROOT/'reports/contact420.json').write_text(json.dumps(report,indent=2))
    print(sum(r['success'] for r in rows),len(rows),[(r['force'],r['reason']) for r in faults])
    from collections import Counter
    print(Counter((r['contact'],r['angle'],r['reason']) for r in rows))
    raise SystemExit(int(not all(r['success'] for r in rows) or not all(r['phases'][-1]=='fault' for r in faults)))
