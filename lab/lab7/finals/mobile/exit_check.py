"""Seed the A-exit regression from the log, then generate fresh feedback on leg 6."""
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
    path=ROOT/'evidence/exit_a'
    f,h,r=setup(path/'config')
    prior=load_start(path/'config')
    configure(h,r,prior)
    from snapshots import load
    n=load('exit_a')
    for x in map(json.loads,(path/'robot.jsonl').read_bytes().splitlines()):
        if x['event']!='sample' or x['control_s']<=n.time:continue
        cmd=n.tick(x['control_s'],x['odom'],x['ir'],x['flags'],False,x['tag'],ir_stamp=x['ir_stamp'])
        if math.dist(cmd,x['cmd'])>1e-7:
            assert n.filter.fixed_yaw and n.i==5 and cmd[0]>0
            return n,cmd,x
    raise AssertionError('No verified recovery')

def drive_leg(seed,delay,dx):
    nav,cmd,q=copy.deepcopy(seed)
    world=World(nav.field,[])
    x,y,a=nav.pose
    x+=dx
    tx,ty=nav.field.tags['1'][:2]
    # One plausible heading from the recorded tag bearing, not surveyed truth.
    a=math.atan2(ty-y,tx-x)-math.atan2(q['tag'][2],q['tag'][1])
    od=q['odom'][:]
    v=w=0.
    commands=deque([(0.,0.)]*delay)
    camera=deque()
    gap=1.
    base=nav.time
    for j in range(1,1451):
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
        od=[od[0]+ds*math.cos(od[2]+da/2),od[1]+ds*math.sin(od[2]+da/2),wrap(od[2]+da),v,w]
        if j%4==0:
            z=math.hypot(tx-x,ty-y)
            phi=wrap(math.atan2(ty-y,tx-x)-a)
            if z>.38 and abs(phi)+.068/z<.366:
                camera.append((j+2,('1',z*math.cos(phi),z*math.sin(phi),.1)))
        tag=camera.popleft()[1] if camera and camera[0][0]<=j else None
        if j%2==1:
            ir=[]
            for theta,offset in zip((77,44,12,-12,-44,-77),nav.h['ir_baseline']):
                distance=min(world.beam(x,y,a+math.radians(theta)+b) for b in (-.045,0.,.045))
                ir.append(int(offset+1380*math.exp(-max(0,distance-nav.h['radius'])/.0195)))
            flags=[v>t for v,t in zip(ir,(260,125,92,92,125,260))]
            stamp=base+j*.05
            sensor=od
        cmd=nav.tick(base+j*.05,sensor,ir,flags,gap<=0,tag,ir_stamp=stamp)
        if nav.i!=5 or nav.state=='fault':break
    return dict(delay_ticks=delay,x_offset_m=dx,elapsed_s=j*.05,min_gap_m=gap,truth=[x,y,a],estimate=nav.pose,
                leg=nav.i+1,state=nav.state,reason=nav.reason,success=nav.i==6 and nav.state=='turn' and gap>0)

if __name__=='__main__':
    seed=initial()
    cases=[drive_leg(seed,k,d) for k in (1,2,3) for d in (-.01,0,.01)]
    (ROOT/'reports/exit_geometry.json').write_text(json.dumps(cases,indent=2))
    for c in cases:print(c['delay_ticks'],c['x_offset_m'],c['leg'],c['state'],c['reason'],round(c['min_gap_m'],3),c['truth'][:2])
    sys.exit(int(not all(c['success'] for c in cases)))
