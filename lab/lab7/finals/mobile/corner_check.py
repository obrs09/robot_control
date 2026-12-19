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

def initial(source='return36'):
    from snapshots import branch
    return branch(source)

def drive_leg(seed,delay,inset,odo_gain,blind=False,*,distance=.12,blocked=False):
    nav,cmd,q,history=copy.deepcopy(seed)
    # Simulate an independent end wall at several possible depths.
    walls=[(-3.022,1.502-inset,-2.25,1.502)]
    if blocked:
        walls.append((-2.55,.998,-2.51,1.502))
    world=World(nav.field,walls)
    x,y,a=nav.pose
    tx,ty=nav.field.tags['2'][:2]
    od=q['odom'][:]
    v,w=od[3:]
    commands=deque(history[-delay:])
    pivot=False
    progress=False
    merge=bool(nav.corner_plan.get("merge"))
    inspected=False
    camera=deque()
    gap=1.
    base=nav.time
    for j in range(1,450):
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
        if j%4==0 and not blind:
            z=math.hypot(tx-x,ty-y)
            phi=wrap(math.atan2(ty-y,tx-x)-a)
            if z>.38 and abs(phi)+.068/z<.366:
                camera.append((j+2,('2',z*math.cos(phi),z*math.sin(phi),.1)))
        tag=camera.popleft()[1] if camera and camera[0][0]<=j else None
        if j%2==1:
            ir=[]
            for theta,offset in zip((77,44,12,-12,-44,-77),nav.h['ir_baseline']):
                ray_distance=min(world.beam(x,y,a+math.radians(theta)+b) for b in (-.045,0.,.045))
                ir.append(int(offset+1380*math.exp(-max(0,ray_distance-nav.h['radius'])/.0195)))
            flags=[v>t for v,t in zip(ir,(260,125,92,92,125,260))]
            stamp=base+j*.05
            sensor=od
        cmd=nav.tick(base+j*.05,sensor,ir,flags,gap<=0,tag,ir_stamp=stamp)
        if nav.state=='inspect_exit':
            inspected=True
        if merge and cmd[0]>0:
            assert pivot and inspected and nav.i==6 and nav.leg_fixes and not blind
        if nav.i==6 and nav.state=='turn' and cmd[1]<0:
            pivot=True
        if nav.i==6 and nav.state=='drive' and nav.travel>distance and nav.leg_fixes:
            progress=True
        if nav.state in ('replan','fault') or progress:break  # first intervention, never a pass
    return dict(delay_ticks=delay,wall_inset_m=inset,odom_gain=odo_gain,elapsed_s=j*.05,
                min_gap_m=gap,truth=[x,y,a],estimate=nav.pose,right_pivot=pivot,fixes=nav.leg_fixes,
                leg=nav.i+1,state=nav.state,reason=nav.reason,success=bool(pivot and progress and gap>0 and not blocked))

if __name__=='__main__':
    from replay import compare
    seed=initial()
    cases=[drive_leg(seed,k,d,g) for k in (1,2,3,4) for d in (0.,.02,.04) for g in (1.,1.05)]
    (ROOT/'reports/return_geometry.json').write_text(json.dumps(cases,indent=2))
    rec=compare(ROOT/'evidence/return36/robot.jsonl')
    rec['plan']=seed[0].corner_plan
    (ROOT/'reports/return_replay.json').write_text(json.dumps(rec,indent=2))
    print(sum(c['success'] for c in cases),'/',len(cases),seed[0].corner_plan)
    for c in cases:
        if not c['success']: print(c)
    sys.exit(int(not all(c['success'] for c in cases)))

