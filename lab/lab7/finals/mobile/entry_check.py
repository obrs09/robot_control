"""Log replay to first changed command and B approach under geometry feedback."""
import json,math,sys,copy
from pathlib import Path
from collections import deque
from simulate import World
from field import wrap
from navigation import Navigator
from survey import configure
from straight import load_start
from field import ROOT,setup


def initial():
    from snapshots import step
    folder=ROOT/'evidence/entry410'
    f,h,r=setup(folder/'config')
    prior=load_start(folder/'config')
    configure(h,r,prior)
    n=Navigator(f,h,r,trial=True,straight=prior)
    rows=[q for q in map(json.loads,(folder/'robot.jsonl').read_bytes().splitlines()) if q['event']=='sample']
    assert len(rows)==5168
    for i,x in enumerate(rows,1):
        cmd=step(n,x)
        if i==5124:
            assert n.state=='settle' and n.corner_plan['action']=='dock_link'
            assert cmd==(0.,0.) and x['cmd']==[0.,-.36]
            return n,cmd,x,[t['cmd'] for t in rows[i-5:i-1]]
        assert n.state==x['state'] and math.dist(cmd,x['cmd'])<1.e-7,i

def drive_leg(seed,delay,inset,odo_gain,blocked=False,offset=0.):
    nav,cmd,q,history=copy.deepcopy(seed)
    # Simulate an independent end wall at several possible depths.
    boxes=[(-.76,3.262-inset,.252,3.262)]
    if blocked:boxes.append((-.30,2.758,-.24,3.262))
    world=World(nav.field,boxes)
    x,y,a=nav.pose
    y+=offset
    tx,ty=nav.route['legs'][8]['to']
    od=q['odom'][:]
    v,w=od[3:]
    commands=deque(history[-delay:])
    pivot=False
    progress=False
    checked=False
    entered=False
    gap=1.
    base=nav.time
    first=None
    for j in range(1,651):
        commands.append(cmd)
        u,b=commands.popleft()
        if not u and abs(b)<.116:b=0.
        v+=.61*(u-v)
        w+=.58*(b-w)
        da=w*.05
        ds=v*.05
        x+=ds*math.cos(a+.5*da)
        y+=ds*math.sin(a+.5*da)
        a=wrap(a+da)
        gap=min(gap,world.distance(x,y)-nav.h['radius'])
        od=[od[0]+ds*math.cos(od[2]+da/2),od[1]+ds*math.sin(od[2]+da/2),wrap(od[2]+da*odo_gain),v,w*odo_gain]
        tag=None  # No forward landmark in the B spur.
        if j%2==1:
            ir=[]
            for theta,baseline in zip((77,44,12,-12,-44,-77),nav.h['ir_baseline']):
                distance=min(world.beam(x,y,a+math.radians(theta)+b) for b in (-.045,0.,.045))
                ir.append(int(baseline+1380*math.exp(-max(0,distance-nav.h['radius'])/.0195)))
            flags=[v>t for v,t in zip(ir,(260,125,92,92,125,260))]
            stamp=base+j*.05
            sensor=od
        cmd=nav.tick(base+j*.05,sensor,ir,flags,gap<=0,tag,ir_stamp=stamp)
        if first is None and cmd!=(0.,0.):
            first=cmd
            assert cmd[0]==0 and cmd[1]>0
        if nav.i==8 and nav.state=='turn' and cmd[1]>0:
            pivot=True
        if nav.state=='inspect_exit':
            checked=True
        if cmd[0]>0:
            assert pivot and checked
            entered=True
        if nav.state=='dwell':
            progress=True
        if nav.state in ('replan','fault') or progress:break  # first intervention, never a pass
    miss=math.hypot(x-tx,y-ty)
    angle=abs(math.degrees(wrap(a-math.pi)))
    return dict(initial_y_offset=offset,first=first,delay_ticks=delay,wall_inset_m=inset,odom_gain=odo_gain,elapsed_s=j*.05,
                min_gap_m=gap,truth=[x,y,a],estimate=nav.pose,left_pivot=pivot,inspected=checked,
                drove=entered,leg=nav.i+1,state=nav.state,reason=nav.reason,miss_m=miss,angle_deg=angle,
                success=bool(pivot and checked and progress and gap>0 and miss<=.018 and angle<=4.))


if __name__=='__main__':
    start=initial()
    print(start[0].corner_plan)
    cases=[drive_leg(start,k,d,g) for k in (1,2,3,4) for d in (0.,.02,.04) for g in (1.,1.035)]
    blocked=drive_leg(start,2,.02,1.,blocked=True)
    offsets=[drive_leg(start,2,0.,g,offset=o) for o in (.02,.033,.05) for g in (1.,1.035)]
    print([(r['initial_y_offset'],round(r['miss_m'],4),r['state'],r['reason'],round(r['min_gap_m'],4)) for r in offsets])
    report=dict(offsets=offsets,plan=start[0].corner_plan,cases=cases,blocked=blocked)
    (ROOT/'reports/entry411.json').write_text(json.dumps(report,indent=2))
    print(sum(q['success'] for q in cases),len(cases),max(q['miss_m'] for q in cases),min(q['min_gap_m'] for q in cases))
    print(next((q for q in cases if not q['success']),cases[0]))
    print(blocked)
    sys.exit(int(not all(q['success'] for q in cases+offsets) or blocked['min_gap_m']<=0 or blocked['state']!='replan'))
