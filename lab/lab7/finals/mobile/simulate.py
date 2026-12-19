"""Closed loop with a separate ground-truth plant. Uses only the standard library."""
from math import exp, sin, cos, hypot, radians, atan2, pi, degrees
import argparse
from collections import deque,Counter
import random
import json
from pathlib import Path
from field import setup, wrap, crossed
from navigation import Navigator,camera_observation
from learned import learn

DT=.05


class World:
    def __init__(self,field,boxes):
        self.map=field
        self.boxes=boxes

    def beam(self,x,y,a):
        dx,dy=cos(a),sin(a)
        t=self.map.ray(x,y,dx,dy,.45)
        for x0,y0,x1,y1 in self.boxes:
            u,v=(x0-x)/(dx or 1e-10),(x1-x)/(dx or 1e-10)
            p,q=(y0-y)/(dy or 1e-10),(y1-y)/(dy or 1e-10)
            enter=max(min(u,v),min(p,q))
            if 0<enter<min(max(u,v),max(p,q),t):
                t=enter
        return t

    def distance(self,x,y):
        d=self.map.clear(x,y)
        for a,b,c,e in self.boxes:
            d=min(d,hypot(max(a-x,0,x-c),max(b-y,0,y-e)))
        return d


def drive(seed=0,case='normal',trace=None,world_boxes=None,*,trial=False,profile=None,repeat=False,
          probe=False,breakaway=None,tag_shift=0.,end_blind=False,
          west_visibility=None,straight=None,plant=None,survey=False,physical_field=None,physical_docks=None):
    f,h,r=setup()
    if survey:
        from survey import configure
        configure(h,r,straight)
    rng=random.Random(seed)
    if straight is None:
        from straight import load_start
        straight=load_start(Path(__file__).parent/'config')
    nav=Navigator(f,h,r,trial=trial,profile=profile,probe=probe,straight=straight)
    boxes={'blocked':[(-.252,.80,.252,.87)],
           'bypass':[(.124,.68,.252,.805)],
           'left':[(-.252,.68,-.124,.805)],
           'right':[(.124,.68,.252,.805)],
           'pinch':[(-.252,.70,-.135,.88),(.135,.70,.252,.88)],
           'joint':[(-2.42,1.394,-2.18,1.432),(-2.552,-.368,-2.518,-.18)]}
    # Optional independent physical layout. Never pass it to Navigator.
    if physical_field is not None:
        f=physical_field
    world=World(f,boxes.get(case,[]) if world_boxes is None else world_boxes)
    stress=case=='stress'
    factor=(1.8 if stress else 1.) if seed else 0.
    def jitter(n):
        return rng.uniform(-n,n)*factor
    x,y,yaw=r['start']
    x+=jitter(.023)
    y+=jitter(.016)
    yaw=radians(yaw+jitter(3.0))
    odo=[0.,0.,0.,0.,0.]
    scale=1+jitter(.014)
    turn=1+jitter(.019)
    curve=jitter(.041)
    gains=[1+jitter(.27) for _ in range(6)]
    if case=='weak':
        gains=[a*b for a,b in zip(gains,(.25,.36,.65,.55,.78,1.5))]
    # Persistent calibration bias, independent of short-term detector noise.
    tag_scales={k:1+jitter(.042) for k in f.tags}
    mount=radians(jitter(1.35))
    dead=.116+jitter(.04)
    delay=rng.choice([1,2,3] if not stress else [2,3,4]) if seed else 2
    if trial:
        # Same robot, fresh setup and noise. Trial lane has no temporary obstacles.
        rng.seed(80000+seed)
        x,y,a=r['start']
        x+=rng.uniform(-.012,.012)
        y+=rng.uniform(-.012,.012)
        yaw=radians(a+rng.uniform(-2,2))
    elif repeat:
        # Replay the hardware, but independently place the car and sample all new noise.
        rng.seed(160000+seed)
        x,y,a=r['start']
        x+=jitter(.023)
        y+=jitter(.016)
        yaw=radians(a+jitter(3.))
    cmds=deque([(0.,0.)]*delay)
    camera=deque()
    v=w=0.
    start_ticks=0
    previous_omega=0.
    max_trim=0
    closest=10.
    docks={}
    waits={}
    entered=None
    modes=Counter()
    contact=False
    state='timeout'
    detail=''
    rec=None
    if trace:
        rec=Path(trace).open('w',encoding='utf8')
    terminal=None
    first_drive=None
    swept=False
    changes=[]
    first_bypass=None
    fan=case in ('fan','fan_loss','fan_drop','fan_clash','fan_wide','oblique','oblique_blind')
    angles=(51,29,5,-6,-34,-61) if case!='fan_wide' else (42,24,3,-4,-38,-57)
    if case in ('oblique','oblique_blind'):
        angles=(32,21,4,-5,-22,-33)
    if fan:
        gains=[a*b for a,b in zip(gains,(1.4,1.7,1.6,.96,1.36,1.2))]
    if plant:
        # Unseen by the controller. Vary gain, clock delay and the starting pose.
        gains=[a*b for a,b in zip(gains,plant['gains'])]
        turn=plant.get('turn',turn)
        delay=plant.get('delay',delay)
        cmds=deque([(0.,0.)]*delay)
    if case=='fan_loss' and trial:
        camera.clear()
    first_reject=None
    closure_seen=False
    isolation=None
    confirmation=None
    occluded=False
    for step in range(20000 if survey else 12000):
        t=step*DT
        if step%2==0:
            ir=[]
            for j,angle in enumerate((77,44,12,-12,-44,-77)):
                a=yaw+radians(angle)
                d=min(world.beam(x,y,a+b) for b in (-.045,0,.045))
                if fan:
                    # Off-centre emitters. Use distinct mounting and optical axes.
                    # The controller never receives the simulated offsets.
                    ex,ey=x+.105*cos(a),y+.105*sin(a)
                    beam=yaw+radians(angles[j])
                    d=.105+min(world.beam(ex,ey,beam+b) for b in (-.08,0,.08))
                gap=max(0,d-.167)
                signal=1380*exp(-gap/.0195)*gains[j]
                power=signal*(1+rng.gauss(0,.06*factor))+rng.gauss(0,1.65*factor)
                ir.append(int(max(0,min(4095,power+[6,3,4,0,3,4][j]))))
            flags=[p>threshold for p,threshold in zip(ir,(260,125,92,92,125,260))]
            sensor=tuple(odo)
        if case in ('fan_loss','fan_clash') and abs(w)>.33 and t>4.:
            occluded=True
        if step%(4 if tag_shift or plant else 5)==0 and case!='blind' and not (case=='fan_loss' and occluded):
            for key,pose in f.tags.items():
                tx,ty,_,i,j,k,q=pose
                if key=='4':
                    ty+=tag_shift
                dx,dy=tx-x,ty-y
                dist=hypot(dx,dy)
                a=wrap(atan2(dy,dx)-yaw)
                normal=-(2*(i*k+q*j)*dx+2*(j*k-q*i)*dy)/dist
                # In a displaced-panel experiment, check the printed corners
                # from the camera origin (33 mm back, 42 mm right of centre).
                visible=abs(a)+.068/dist<.366
                if tag_shift and key=='4':
                    depth=dist*cos(a)+.033
                    visible=depth>0 and abs(dist*sin(a)+.042)+.068<.366*depth
                if (.38<dist<3.45 and visible and normal>.58 and
                    f.ray(x,y,dx/dist,dy/dist)>=dist-.01 and
                    ((tag_shift and key=='4') or rng.random()>(.65 if stress else .26))):
                    z=dist*(1+jitter(.024))+jitter(.008)
                    a+=radians(jitter(.85))+mount
                    if seed and rng.random()<.035:
                        z+=.8
                    # Optical centre is behind and right of the base origin.
                    # Simulated range inflation differs between printed panels.
                    optical_scale={'3':.906,'4':.843,'6':.765}.get(key,.91)*tag_scales[key]
                    forward,lateral=z*cos(a)+.033,z*sin(a)+.042
                    depth=(forward+.023*lateral)/optical_scale
                    cam=((.024*forward-lateral)/optical_scale,-.071*depth,depth)
                    latency=2 if tag_shift else 4
                    camera.append((step+latency,camera_observation(h,key,cam,latency*DT)))
        tag=camera.popleft()[1] if camera and camera[0][0]<=step else None
        if west_visibility and tag and tag[0]=='4' and tag[1]>west_visibility:
            tag=None
        if end_blind and x<-2.58 and .93<y<1.44:
            ir[2:4]=[4,0]
            flags[2:4]=[False,False]
        if case=='conflict' and not trial and t>.45 and step%5==0 and y<.73:
            # Fresh, consistent but impossible displacement of the expected tag.
            tag=('3',2.48-y,0.,.1)
        if case=='fan_clash' and occluded and tag:
            tag=(tag[0],tag[1],tag[2]+.85,tag[3])
        if not trial and case in ('silence','fan_drop','oblique_blind') and y>.32:
            tag=None
            if case=='silence':
                ir=[6,3,4,0,3,4]
                flags=[False]*6
        if case=='frozen':
            ir=[7,4,5,1,4,5]
            flags=[False]*6
        if entered is not None:
            # Assess the entire waiting interval, including residual inertia.
            key,start,target,angle=entered
            peak=docks[key]
            peak[0]=max(peak[0],hypot(target[0]-x,target[1]-y))
            peak[1]=max(peak[1],abs(degrees(wrap(yaw-angle))))
            waits[key]=t-start
        if isinstance(nav,Navigator) and nav.state in ('dwell','dock_wait') and t-nav.enter>=r['dwell_s'][nav.leg['dock']]:
            from station import prompt
            nav.departure=prompt(nav)
        cmd=nav.tick(t,sensor,ir,flags,contact,tag,**({'ir_stamp':(step//2)*2*DT} if isinstance(nav,Navigator) else {}))
        max_trim=max(max_trim,getattr(nav,'no_response',0))
        if nav.state=='verify':
            closure_seen=True
        if nav.mode=='bypass' and first_bypass is None:
            first_bypass=dict(t=t,y=y,w=cmd[1],leg=nav.i+1)
        if cmd[0]>0 and first_drive is None:
            first_drive=t
        swept|=nav.state in ('scan','scan_brake')
        if nav.state!='dwell':
            entered=None
        cmds.append(cmd)
        modes[nav.mode]+=1
        if rec and (step%2==0 or nav.events):
            rec.write(json.dumps(dict(t=round(t,3),truth=[x,y,yaw],pose=nav.pose,
                       odom=sensor,raw=ir,flags=flags,tag=tag,cmd=cmd,state=nav.state,
                       leg=nav.i+1,mode=nav.mode,events=nav.events))+'\n')
        for ev in nav.events:
            if ev['reason'].startswith('tag bearing isolated'):
                isolation=ev
            if ev['reason']=='end wall independently confirmed':
                confirmation=ev
            changes.append((round(t,3),ev['leg'],ev['state'],ev['reason']))
            if ev.get('scan') and not first_reject:
                first_reject=ev['scan'].get('rejected')
            if ev['state']=='dwell':
                dx,dy=(physical_docks or {}).get(ev['dock'],nav.leg['to'])
                docks[ev['dock']]=[hypot(dx-x,dy-y),abs(degrees(wrap(yaw-nav.angle)))]
                entered=(ev['dock'],t,(dx,dy),nav.angle)
        nav.events.clear()
        if nav.state in ('done','fault','probe_done') and terminal is None:
            terminal=step
            state=nav.state
            detail=nav.reason
            if state=='done':
                if (not crossed(f,h,x,y) or list(docks)!=['A','B','C']
                        or any(waits.get(k,-1)+1e-8<r['dwell_s'][k] for k in docks)):
                    state='finish_miss'
                elif any(d>.018 or a>4 for d,a in docks.values()):
                    state='dock_miss'
        # Drain delayed commands and motor inertia even after a terminal stop.
        if terminal is not None and step-terminal>=delay+12:
            if contact:
                state='collision'
            elif state=='done' and not crossed(f,h,x,y):
                state='finish_miss'
            break
        u,b=cmds.popleft()
        if breakaway:
            threshold,ticks=breakaway
            # A stopped base may need sustained torque before moving.
            # The motor sees delayed commands, never controller state.
            start_ticks=start_ticks+1 if b*previous_omega>0 else int(b!=0.)
            previous_omega=b
            if abs(u)<.018 and abs(v)<.012 and abs(w)<.055 and (
                    abs(b)<threshold or start_ticks<ticks):
                b=0.
        if abs(u)<.018:
            u=0.
            if abs(b)<dead:
                b=0.
        v+=.61*(u-v)
        w+=.58*(b-w)
        # Integrate the plant twice per control interval to check swept clearance.
        da=(w*turn+v*curve)*DT+jitter(.0007)*abs(w)+jitter(.00025)*abs(v)*8
        ds=v*scale*DT
        for _ in range(2):
            x+=ds*.5*cos(yaw+da*.25)
            y+=ds*.5*sin(yaw+da*.25)
            yaw=wrap(yaw+da*.5)
            closest=min(closest,world.distance(x,y)-.167)
            if closest<=0:
                contact=True
        a=odo[2]
        odo=[odo[0]+DT*v*cos(a+DT*w/2),odo[1]+DT*v*sin(a+DT*w/2),
             wrap(a+DT*w),round(v/.004)*.004,round(w/.061)*.061]
    if rec:
        rec.close()
    return dict(seed=seed,case=case,result=state,leg=nav.i+1,reason=detail,t=round(t,2),
                min_gap=round(closest,4),contact=contact,docks=docks,tags=nav.used,
                end=[round(z,4) for z in (x,y,yaw)],estimate=[round(z,4) for z in nav.pose],
                modes=dict(modes),params=dict(scale=scale,turn=turn,curve=curve,delay=delay,dead=dead),
                scan=None,scale_history=nav.scale_samples,waits=waits,
                first_drive=first_drive,swept=swept,first_bypass=first_bypass,
                verification=closure_seen,fit_rejection=first_reject,
                stationary=abs(v)<.012 and abs(w)<.055,max_trim=max_trim,
                isolation=isolation,confirmation=confirmation,
                transitions=changes if case in EXTRA else None,
                straight_fix=getattr(nav,'straight_fix',None),
                learned=learn(nav,'simulation') if not survey and trial and nav.straight_fix and state=='done'
                        and len(nav.scale_samples)>=2 else None)


def second_race(first):
    if first.get('trial_result')!='done':
        return first
    profile=json.loads(json.dumps(first['profile']))
    race=drive(first['seed'],first['case'],profile=profile,repeat=True)
    race.update(trial_result=first['trial_result'],profile=profile)
    return race


def run(seed=0,case='normal',trace=None,world_boxes=None):
    practice=drive(seed,case,world_boxes=[],trial=True)
    # This is a serialized snapshot, never the prior Navigator or simulator pose.
    record=json.loads(json.dumps(practice['learned']))
    if (record is None or practice['result']!='done' or not practice['stationary']
            or practice['contact'] or practice['min_gap']<=0):
        practice['result']='trial_failed'
        return practice
    race=drive(seed,case,trace,world_boxes,profile=record)
    race.update(profile=record,trial_result=practice['result'],trial_time=practice['t'],
                trial_docks=practice['docks'],trial_gap=practice['min_gap'],trial_waits=practice['waits'])
    return race


EXTRA=['left','right','pinch','conflict','silence','fan','fan_loss','fan_clash','fan_drop','fan_wide','frozen',
       'oblique','oblique_blind']

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--case',choices=['normal','blind','joint','stress','blocked','bypass','weak']+EXTRA,default='normal')
    p.add_argument('--seed',type=int,default=0)
    p.add_argument('-n',type=int,default=1)
    p.add_argument('--trace')
    p.add_argument('--output')
    args=p.parse_args()
    rows=[run(args.seed+i,args.case,args.trace if not i else None) for i in range(args.n)]
    if args.output:
        Path(args.output).write_text(json.dumps(rows,indent=2),encoding='utf8')
    for row in rows:
        print(json.dumps(row))
    print(Counter((row['result'],row['reason']) for row in rows))
