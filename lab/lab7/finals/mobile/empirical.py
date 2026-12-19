"""Fixed-map closed loop using recorded response functions and exposure tapes.
No RNG, no recorded motor commands during the simulation, no ROS.
"""
from collections import deque,Counter
from math import atan2,cos,sin,hypot,pi,radians,degrees,dist
from statistics import median
import json,gzip,sys,argparse
from functools import lru_cache
from concurrent.futures import ProcessPoolExecutor
from field import ROOT,setup,crossed,wrap
from navigation import Navigator
from straight import load_start
from learned import learn
from survey import configure
from simulate import DT
from identify import DATA,REPORT

@lru_cache(None)
def model():
    return json.loads((REPORT/'identified414.json').read_bytes())

@lru_cache(None)
def recording(name):
    return json.load(gzip.open(DATA/(name+'.tape.gz')))

class Plant:
    def __init__(self,index,f,h,r,omit=None):
        m=model()
        self.f,self.h=f,h
        self.omit=omit
        self.index=index
        p=m['profiles'][index]
        self.id=p['run']
        self.tape=recording(self.id)
        self.kernels=p['kernels']
        self.inputs=deque(maxlen=len(self.kernels[0]))
        self.odom_ticks=set(self.tape['odom_ticks'])
        self.ir_ticks=set(self.tape['ir_ticks'])
        self.velocity_step=p['velocity_step']
        self.turn=m['spin_ratios'][index%len(m['spin_ratios'])]
        self.odo=[0.,0.,0.]
        self.sensor=[0.]*5
        self.v=self.w=0.
        self.quiet=self.tape['quiet']
        self.curves={int(k):v for k,v in m['ir_angular'].items()}
        self.irpower=m['ir_power']
        self.max_range=f.ray(*r['start'][:2],1.,0.)*(2*max(map(max,self.curves.values())))**(1/self.irpower)
        self.thresholds=m['thresholds']
        self.half=f.ray(*r['start'][:2],1.,0.)
        self.gap=f.clear(*r['start'][:2])-h['radius']
        self.hit=False
        self.deliver=deque()
        self.due=0
        self.events=Counter()
        self.panels={}
        self.sources={}
        # No observation of panel 5 in the corpus. Transfer timing and local
        # noise only from a long straight. Its systematic error is unknown.
        train=m['profiles'][:m['split']]
        for key,segment in [('3','1'),('4','2'),('6','3'),('1','6'),('2','7'),('5','7')]:
            pool=[q for q in train if segment in q['range_per_wheel']]
            q=p if segment in p['range_per_wheel'] else pool[index%len(pool)]
            g=q['range_per_wheel'][segment]
            angle=q['axis_bias'][segment]
            frames=recording(q['run'])['vision'][segment]
            self.panels[key]=(g if key!='5' else 1.,angle if key!='5' else 0.,frames)
            self.sources[key]=q['run']
        self.x,self.y,a=r['start']
        self.yaw=radians(a)
        x,y=f.tags['3'][:2]
        self.initial=hypot(x-self.x,y-self.y)
        self.initial_measured=p['initial_range']
        ref=median(q['initial_bearing'] for q in train)
        # Effective launch misalignment. Lateral placement and camera yaw
        # cannot be individually recovered from this single bearing.
        self.yaw+=ref-p['initial_bearing']
        self.mount=ref-wrap(atan2(y-self.y,x-self.x)-radians(a))
        self.xcam,self.ycam=h['base_from_camera'][:2]
        self.calls=0
        self.pulses=m['pulses']
        self.pulse_used=Counter()
        self.was_quiet=False
        self.quiet_ticks=0
        self.pending=None
        self.extra=deque()

    def light(self):
        # Four full scans tabulate the response of each channel to a wall
        # normal at the known start width. At an edge use the closest point.
        x,y,a=self.x,self.y,self.yaw
        power=[0.]*6
        for vertical,line,lo,hi in self.f.edges:
            if vertical:dx,dy=line-x,max(lo,min(y,hi))-y
            else:dx,dy=max(lo,min(x,hi))-x,line-y
            d=hypot(dx,dy)
            if d>self.max_range or d==0:continue
            angle=degrees(wrap(atan2(dy,dx)-a))
            if abs(angle)>90:continue
            k=min(85,int(angle//5)*5)
            frac=(angle-k)/5
            u,v=self.curves[k],self.curves[k+5]
            factor=(self.half/d)**self.irpower
            for j in range(6):
                power[j]=max(power[j],factor*(u[j]+frac*(v[j]-u[j])))
        quiet=self.quiet[self.calls%len(self.quiet)]
        self.calls+=1
        raw=[max(0,min(4095,round(q+v))) for q,v in zip(quiet,power)]
        return raw,[t is not None and v>=t for t,v in zip(self.thresholds,raw)]

    def camera(self,step,wanted):
        if step>=self.due:
            # Projection matrix and half the printed square from config.
            x,y,a=self.x,self.y,self.yaw
            ca,sa=cos(a),sin(a)
            cx=x+self.xcam*ca-self.ycam*sa
            cy=y+self.xcam*sa+self.ycam*ca
            choices=[]
            for key,(tx,ty,_,i,j,k,q) in self.f.tags.items():
                if key!=wanted or key==self.omit:continue
                dx,dy=tx-cx,ty-cy
                u,v=dx*ca+dy*sa,-dx*sa+dy*ca
                if u<=0 or v+.068>u*673.812810/1637.300415 or v-.068< -u*(1280-673.812810)/1637.300415:continue
                if (i*k+q*j)*dx+(j*k-q*i)*dy>=0:continue
                d=hypot(dx,dy)
                if self.f.ray(cx,cy,dx/d,dy/d)<d-1e-6:continue
                choices.append((d,key,u,v))
            if choices:
                d,key,u,v=min(choices)
                g,angle,frames=self.panels[key]
                idx=self.events[key]%len(frames)
                duration,age,dr,da,_=frames[idx]
                self.events[key]+=1
                self.due=step+max(1,round(duration/DT))
                if key=='3':
                    # Interpolate from X to the end of the first measured
                    # straight. Below it use a proportional continuation.
                    m=hypot(u+self.xcam,v+self.ycam)
                    end=self.initial-R_FIRST
                    pivot=self.initial_measured-g*R_FIRST
                    depth=(self.initial_measured+g*(m-self.initial)) if m>=end else pivot*m/end
                    side=self.initial*self.mount+angle*(max(m,end)-self.initial)
                    g=depth/m
                    angle=atan2(side,max(m,end))
                theta=atan2(v,u)+angle+da
                measured=d*g+dr
                obs=(key,self.xcam+measured*cos(theta),self.ycam+measured*sin(theta),age)
                self.deliver.append((step+round(age/DT),obs))
        if self.deliver and self.deliver[0][0]<=step:
            return self.deliver.popleft()[1]
        return None

    def sense(self,step,wanted):
        i=step%self.tape['length']
        if i in self.odom_ticks:
            self.odom_ns=(step+1)*50000000
            self.sensor=[*self.odo,*[round(a/b)*b for a,b in zip((self.v,self.w),self.velocity_step)]]
        if i in self.ir_ticks:
            self.ir,self.flags=self.light()
            self.ir_stamp=step*DT
        return self.sensor,self.ir,self.flags,self.camera(step,wanted)

    def advance(self,command):
        # A short isolated turn pulse behaves differently from sustained
        # motion. Buffer until its length is known, then apply measured
        # signed encoder travel via the identified angular response.
        v,w=command
        prior=self.pending
        self.quiet_ticks=self.quiet_ticks+1 if not v and not w else 0
        if prior:
            omega,length=prior
            if not v and w==omega and length<4:
                self.pending=(omega,length+1)
                command=(0.,0.)
            else:
                key=str(round(abs(omega),3))+'/'+str(length)
                self.pending=None
                if v==0. and w==0. and key in self.pulses:
                    options=self.pulses[key]
                    delta=options[(self.index+self.pulse_used[key])%len(options)]
                    self.pulse_used[key]+=1
                    response=self.kernels[1][length:]
                    if sum(response)==0:response=[1.]
                    self.extra.extend((1 if omega>0 else -1)*delta*x/(DT*sum(response)) for x in response)
                else:
                    for i in range(min(length,len(self.inputs))):self.inputs[i]=(0.,omega)
        elif self.was_quiet and not v and abs(w) in (.205,.245,.285):
            self.pending=(w,1)
            command=(0.,0.)
        self.was_quiet=self.quiet_ticks>=5
        self.inputs.appendleft(command)
        self.v,self.w=[sum(k*u[j] for k,u in zip(row,self.inputs)) for j,row in enumerate(self.kernels)]
        if self.extra:self.w+=self.extra.popleft()
        ds,da=self.v*DT,self.w*DT
        a=self.odo[2]+da/2
        self.odo[0]+=ds*cos(a)
        self.odo[1]+=ds*sin(a)
        self.odo[2]=wrap(self.odo[2]+da)
        # No motion capture was logged. Use nominal metre scale, without
        # inventing a wheel slip distribution, and measured loop yaw closure.
        da*=self.turn
        for _ in range(2):
            self.x+=ds*.5*cos(self.yaw+da*.25)
            self.y+=ds*.5*sin(self.yaw+da*.25)
            self.yaw=wrap(self.yaw+da*.5)
            self.gap=min(self.gap,self.f.clear(self.x,self.y)-self.h['radius'])
            if self.gap<=0:self.hit=True

R_FIRST=setup()[2]['legs'][0]['length']
def drive(index,mode='trial',variant='current',omit=None,profile=None,trace=False,disturbance=None,from_station=None,back_cm=0.):
    f,h,r=setup()
    prior=load_start(ROOT/'config')
    if mode=='survey':configure(h,r,prior)
    from panels import load
    n=Navigator(f,h,r,trial=mode!='race',straight=prior,profile=profile,
                panels=load() if variant=='current' else None,from_station=from_station,back_cm=back_cm)
    bot=Plant(index,f,h,r,omit)
    expected=[l['dock'] for l in r['legs'][n.i:] if l.get('dock')]
    if n.station_start:
        # Plant's optical calibration stays referenced to X. Only move its body.
        bot.x,bot.y,bot.yaw=n.pose
        bot.gap=f.clear(bot.x,bot.y)-h['radius']
    stop=None;docks={};waits={};enter=None;states=[];point=None
    exit_fixes={}
    cmd=(0.,0.)
    for step in range(20000):
        t=step*DT
        if omit=='3return':
            bot.omit='3' if n.i==7 and n.travel<n.h['radius'] else None
        if omit in ('5leg11','5leg14','3leg8'):
            masked_tag,masked_leg=omit.split('leg')
            bot.omit=masked_tag if n.i+1==int(masked_leg) else None
        o,ir,flags,tag=bot.sense(step,n.wanted_tag())
        old=n.state
        if disturbance is not None:
            o=disturbance(n,o,bot.odom_ns,cmd)
        # Simulated operator only. The Pi requires a matching keyboard message.
        if n.state in ('dwell','dock_wait') and t-n.enter>=r['dwell_s'][n.leg['dock']]:
            from station import prompt
            n.departure=prompt(n)
        cmd=n.tick(t,o,ir,flags,bot.hit,tag,ir_stamp=bot.ir_stamp,
                   odom_stamp_ns=bot.odom_ns,odom_frames=('odom','base_footprint'),previous_cmd=cmd)
        if disturbance is not None:disturbance.observe(n,cmd)
        if n.leg.get('tag')=='5':
            exit_fixes[n.i+1]=n.leg_fixes
        if n.state!=old:
            states.append([round(t,3),n.i+1,n.state,n.reason,round(n.errors()[0],4),
                       [round(z,4) for z in (bot.x,bot.y,bot.yaw)], [round(z,4) for z in n.pose]])
            if n.state=='dwell':
                key=n.leg['dock']
                enter=t
                docks[key]=[dist((bot.x,bot.y),n.leg['to']),abs(degrees(wrap(bot.yaw-n.angle)))]
            if old=='dwell':waits[key]=t-enter
        n.events.clear()
        if n.state in ('fault','done') and stop is None:
            stop=step
            point=dict(leg=n.i+1,state=n.state,reason=n.reason,estimate=n.pose,truth=[bot.x,bot.y,bot.yaw],
                       support_m=n.path_s-n.last_support,uncertainty=n.uncertainty,leg_fixes=n.leg_fixes)
        bot.advance(cmd)
        if stop is not None and step-stop>len(bot.kernels[0])+2:break
    result='timeout' if stop is None else n.state
    stationary=abs(bot.v)<.012 and abs(bot.w)<.055
    if stop is None:
        point=dict(leg=n.i+1,state=n.state,reason=n.reason,estimate=n.pose,truth=[bot.x,bot.y,bot.yaw],
                   travel_m=n.travel,fixes=n.leg_fixes,view=n.view_run,command=cmd)
    bad=[key for key,(d,a) in docks.items() if d>.018 or a>4]
    if bot.hit:result='collision'
    elif result=='done':
        if list(docks)!=expected or not crossed(f,h,bot.x,bot.y) or not stationary or any(waits.get(k,-1)+1e-8<r['dwell_s'][k] for k in docks):result='finish_miss'
        elif bad:result='dock_miss'
    learned=None
    if result=='done' and mode=='trial' and not from_station and len(n.scale_samples)>=2:learned=learn(n,'simulation')
    return dict(run=bot.id,station_start=n.station_start,mode=mode,variant=variant,omit=omit,part=model()['profiles'][index]['part'],
            result=result,reason=n.reason,leg=n.i+1,t=round(t,2),stationary=stationary,docks=docks,missed=bad,
            final_truth=[bot.x,bot.y,bot.yaw],waits=waits,minimum_gap=bot.gap,contact=bot.hit,stop=point,exposures=dict(bot.events),
            launch_adjustment=n.launch_adjustment,exit_fixes=exit_fixes,wheel_tail=n.tail.status(),pulses=dict(bot.pulse_used),sources=bot.sources,trace=states if trace else None,profile=learned,scale_samples=n.scale_samples)

def run(row):
    index,mode,variant,omit=row
    profile=None
    if mode=='race':
        # Trial on a different measured response profile. No pose is reused.
        src=(index+1)%model()['split']
        trial=drive(src,'trial',variant,omit=omit)
        profile=trial['profile']
        if not profile:raise RuntimeError('Prior trial did not yield a valid profile')
    d=drive(index,mode,variant,omit=omit,trace=True,profile=profile)
    if profile:d['profile_run']=trial['run']
    print(index,mode,d['result'],d['leg'],d['reason'],[round(x[0]*1000,2) for x in d['docks'].values()],round(d['minimum_gap'],3),flush=True)
    return d

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--mode',choices=['survey','trial','race','both'],default='both')
    p.add_argument('--omit',choices=['3','5','5leg11','5leg14','3leg8','3return'])
    p.add_argument('--baseline',action='store_true')
    p.add_argument('--part',choices=['train','test','all'],default='all')
    p.add_argument('--workers',type=int,default=4)
    a=p.parse_args()
    variant='baseline' if a.baseline else 'current'
    tasks=[(i,mode,variant,a.omit) for i,d in enumerate(model()['profiles']) if a.part in ('all',d['part'])
           for mode in (['trial','survey'] if a.mode=='both' else [a.mode])]
    with ProcessPoolExecutor(max_workers=a.workers) as pool:rows=list(pool.map(run,tasks))
    name='empirical435_'+variant+'_'+a.part+'_'+a.mode+('_no'+a.omit if a.omit else '')+'.json'
    (REPORT/name).write_text(json.dumps(rows,indent=1),encoding='utf8')
    print(Counter((r['mode'],r['result']) for r in rows))
    raise SystemExit(int(any(r['result']!='done' for r in rows)))

