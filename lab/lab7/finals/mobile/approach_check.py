"""V4.6 local geometry from frozen V4.5 pre-decision state. See snapshots.py."""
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
    from snapshots import branch
    return branch('approach37')

def drive_leg(seed,delay,inset,odo_gain,blocked=False):
    nav,cmd,q,history=copy.deepcopy(seed)
    # Simulate an independent end wall at several possible depths.
    boxes=[(-3.022,-.802,-2.10,-.802+inset)]
    if blocked:boxes.append((-2.555,-.802,-2.50,-.298))
    world=World(nav.field,boxes)
    x,y,a=nav.pose
    tx,ty=nav.route['legs'][3]['to']
    od=q['odom'][:]
    v,w=od[3:]
    commands=deque(history[-delay:])
    pivot=False
    progress=False
    checked=False
    entered=False
    gap=1.
    base=nav.time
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
        tag=None  # No forward landmark in the A spur.
        if j%2==1:
            ir=[]
            for theta,offset in zip((77,44,12,-12,-44,-77),nav.h['ir_baseline']):
                distance=min(world.beam(x,y,a+math.radians(theta)+b) for b in (-.045,0.,.045))
                ir.append(int(offset+1380*math.exp(-max(0,distance-nav.h['radius'])/.0195)))
            flags=[v>t for v,t in zip(ir,(260,125,92,92,125,260))]
            stamp=base+j*.05
            sensor=od
        cmd=nav.tick(base+j*.05,sensor,ir,flags,gap<=0,tag,ir_stamp=stamp)
        if nav.i==3 and nav.state=='turn' and cmd[1]>0:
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
    angle=abs(math.degrees(wrap(a)))
    return dict(delay_ticks=delay,wall_inset_m=inset,odom_gain=odo_gain,elapsed_s=j*.05,
                min_gap_m=gap,truth=[x,y,a],estimate=nav.pose,left_pivot=pivot,inspected=checked,
                drove=entered,leg=nav.i+1,state=nav.state,reason=nav.reason,miss_m=miss,angle_deg=angle,
                success=bool(pivot and checked and progress and gap>0 and miss<=.018 and angle<=4.))

if __name__=='__main__':
    from replay import compare
    seed=initial()
    cases=[drive_leg(seed,k,d,g) for k in (1,2,3,4) for d in (0.,.02,.04) for g in (1.,1.035)]
    (ROOT/'reports/approach_geometry.json').write_text(json.dumps(cases,indent=2))
    rec=compare(ROOT/'evidence/approach37/robot.jsonl')
    rec['plan']=seed[0].corner_plan
    (ROOT/'reports/approach_replay.json').write_text(json.dumps(rec,indent=2))
    print(sum(c['success'] for c in cases),'/',len(cases),seed[0].corner_plan)
    for c in cases:
        if not c['success']: print(c)
    print('blocked',drive_leg(seed,2,.02,1.,blocked=True))
    sys.exit(int(not all(c['success'] for c in cases)))
