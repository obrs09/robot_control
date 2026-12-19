"""V4.6 local geometry from frozen V4.5 pre-decision state. See snapshots.py."""
from collections import deque
from copy import deepcopy
import json, math
from field import ROOT,setup,wrap
from navigation import Navigator
from simulate import World
from straight import load_start
from survey import configure
from replay import compare

src=ROOT/'evidence/west35'
def initial():
    from snapshots import branch
    return branch('west35')

def approach(seed,delay,gain,response):
    nav,cmd,q,history=deepcopy(seed)
    world=World(nav.field,[])
    x,y,a=nav.pose
    tx,ty=nav.field.tags['4'][:2]
    # Simulated displaced panel, consistent with the measured wall tangent.
    ty+=.132
    od=list(q['odom'])
    v,w=od[3:]
    commands=deque(history[-delay:])
    base=nav.time
    gap=1.
    peak=0.
    guard=False
    camera=deque()
    sensor=od
    ir,flags,stamp=q['ir'],q['flags'],q['ir_stamp']
    def expose(j):
        dx,dy=tx-x,ty-y
        f=dx*math.cos(a)+dy*math.sin(a)
        l=dy*math.cos(a)-dx*math.sin(a)
        if f>.37 and abs(l+.042)+.068<.366*(f+.033):
            camera.append((j+2,('4',f,l,.1)))
    expose(0)
    for j in range(1,301):
        commands.append(cmd)
        u,b=commands.popleft()
        if not u and abs(b)<.116:b=0.
        v+=.61*(u-v)
        w+=.58*(response*b-w)
        da=w*.05
        ds=v*.05
        x+=ds*math.cos(a+.5*da)
        y+=ds*math.sin(a+.5*da)
        a=wrap(a+da)
        gap=min(gap,world.distance(x,y)-nav.h['radius'])
        od=[od[0]+ds*math.cos(od[2]+da/2),od[1]+ds*math.sin(od[2]+da/2),wrap(od[2]+da),v,w]
        if j%4==0:expose(j)
        tag=camera.popleft()[1] if camera and camera[0][0]<=j else None
        if j%2==0:
            sensor=od
            ir=[]
            for k,(theta,offset) in enumerate(zip((77,44,12,-12,-44,-77),nav.h['ir_baseline'])):
                distance=min(world.beam(x,y,a+math.radians(theta)+b) for b in (-.045,0.,.045))
                ir.append(int(offset+(gain if k==5 else 1)*1380*math.exp(-max(0,distance-nav.h['radius'])/.0195)))
            flags=[z>t for z,t in zip(ir,(260,125,92,92,125,260))]
            stamp=base+j*.05
        cmd=nav.tick(base+j*.05,sensor,ir,flags,gap<=0,tag,ir_stamp=stamp)
        if nav.i!=1 or nav.state=='fault':break
        guard=guard or bool(nav.range_guard)
        peak=max(peak,abs(nav.errors()[2]))
    return dict(delay=delay,gain=gain,response=response,gap=gap,peak=peak,seconds=j*.05,
                guard=guard,leg=nav.i+1,state=nav.state,reason=nav.reason,truth=[x,y,a],
                success=guard and gap>0 and nav.i==2 and nav.state=='turn')

if __name__=='__main__':
    seed=initial()
    result=[approach(seed,d,g,r) for d in (1,2,3,4) for g in (1,3,6,9) for r in (1.,1.6)]
    (ROOT/'reports/west_geometry.json').write_text(json.dumps(result,indent=2))
    (ROOT/'reports/west_replay.json').write_text(json.dumps(compare(src/'robot.jsonl'),indent=2))
    for v in result:
        if not v['success']: print(v)
    print(sum(q['success'] for q in result),'/',len(result),'peak rad',max(v['peak'] for v in result))
    raise SystemExit(int(not all(q['success'] for q in result)))
