"""V4.6 local geometry from frozen V4.5 pre-decision state. See snapshots.py."""
import copy, json, math, random
from collections import deque
from field import ROOT, setup, wrap
from navigation import Navigator
from simulate import World
from straight import load_start
from survey import configure
from replay import compare

path=ROOT/'evidence/straight39'
def initial():
    from snapshots import branch
    return branch('straight39')

def drive(seed,delay,gain,dy,side=5,*,intrusion=0.,response=1.,physical_tag=None,physical_pose=None):
    nav,cmd,q,history=copy.deepcopy(seed)
    boxes=[]
    if intrusion:
        # Unknown wall offset only in the plant. Keep the navigator map unchanged.
        boxes=[(-1.7,.998,-.252,.998+intrusion) if side==5 else
               (-1.7,1.502-intrusion,-.252,1.502)]
    world=World(nav.field,boxes)
    x,y,a=physical_pose or nav.pose
    y+=dy
    tx,ty=physical_tag or nav.field.tags['2'][:2]
    od=q['odom'][:]
    v,w=od[3:]
    commands=deque(history[-delay:])
    camera=deque()
    gap=1.
    base=nav.time
    rng=random.Random(470+delay)
    peak=stops=peak_ir=flag_ticks=0
    for j in range(1,1501):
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
        peak=max(peak,abs(y-1.25))
        od=[od[0]+ds*math.cos(od[2]+da/2),od[1]+ds*math.sin(od[2]+da/2),wrap(od[2]+da*1.025),v,w*1.025]
        if j%4==0 and rng.random()>.25:
            z=math.hypot(tx-x,ty-y)
            phi=wrap(math.atan2(ty-y,tx-x)-a)
            if z>.38 and abs(phi)+.068/z<.366:
                depth=z*1.034+rng.gauss(0,.006)
                phi+=rng.gauss(0,.004)
                camera.append((j+2,('2',depth*math.cos(phi),depth*math.sin(phi),.1)))
        tag=camera.popleft()[1] if camera and camera[0][0]<=j else None
        if j%2==1:
            ir=[]
            for k,(theta,offset) in enumerate(zip((77,44,12,-12,-44,-77),nav.h['ir_baseline'])):
                distance=min(world.beam(x,y,a+math.radians(theta)+b) for b in (-.045,0.,.045))
                signal=1380*math.exp(-max(0,distance-nav.h['radius'])/.0195)
                ir.append(int(max(0,min(4095,offset+signal*(gain if k==side else 1.)*rng.uniform(.84,1.16)+rng.gauss(0,1.5)))))
            peak_ir=max(peak_ir,ir[side])
            flags=[v>t for v,t in zip(ir,(260,125,92,92,125,260))]
            flag_ticks+=int(flags[side])
            stamp=base+j*.05
            sensor=od
        cmd=nav.tick(base+j*.05,sensor,ir,flags,gap<=0,tag,ir_stamp=stamp)
        if nav.state=='drive' and cmd[0]==0:stops+=1
        if nav.state=='fault' or nav.i!=6:break
    return dict(intrusion=intrusion,response=response,flag_frames=flag_ticks,delay=delay,gain=gain,dy=dy,side=side,gap=gap,peak_cross=peak,peak_ir=peak_ir,
                stops=stops,elapsed=j*.05,truth=[x,y,a],leg=nav.i+1,state=nav.state,reason=nav.reason,
                success=bool(nav.i==7 and nav.state=='turn' and gap>0 and abs(x)<.035 and abs(y-1.25)<.035))

if __name__=='__main__':
    seed=initial()
    cases=[drive(seed,k,g,d,side) for k in (1,2,3,4) for g in (3.,6.,9.)
           for d in (-.008,0.,.008) for side in (0,5)]
    (ROOT/'reports/lane_geometry.json').write_text(json.dumps(cases,indent=2))
    (ROOT/'reports/lane_replay.json').write_text(json.dumps(compare(path/'robot.jsonl'),indent=2))
    print(sum(q['success'] for q in cases),len(cases),'max cross',max(q['peak_cross'] for q in cases))
    for q in cases:
        if not q['success']:print(q)
    raise SystemExit(int(not all(q['success'] for q in cases)))

