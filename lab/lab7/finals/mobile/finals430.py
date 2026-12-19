"""Two real prefixes. After divergence or end of recording only simulated feedback is used."""
import gzip,json,math
from copy import deepcopy
from functools import lru_cache
from unittest.mock import patch
from field import ROOT,setup,crossed,wrap
from navigation import Navigator
from straight import load_start
from panels import load
from survey import configure
from decisions424 import sample
from empirical import Plant,DT
from robot import Lease,ZERO
from station import prompt
import deadline

from field_state433 import restore

@lru_cache(None)
def prefix(label):
    # Archived V4.32 inputs before C Enter and the last B tick isolate
    # these decisions even though V4.33 already differs on upstream turns.
    folder=ROOT/'evidence/departure433'
    p=folder if label=='C' else ROOT/'evidence/finals430'/label
    rows=[json.loads(line)for line in gzip.open(p/'robot.jsonl.gz','rb')]
    ss=[q for q in rows if q['event']=='sample']
    if label in ('C','departure'):
        name='C' if label=='C' else 'B'
        n,cmd,start=restore(name,ss)
    else:
        cfg=p/'config'
        f,h,r=setup(cfg)
        prior=load_start(cfg)
        configure(h,r,prior)
        n=Navigator(f,h,r,straight=prior,trial=True,panels=load(cfg))
        start,cmd=0,None
    for i in range(start,len(ss)):
        q=ss[i]
        cmd=sample(n,q,cmd)
        n.events.clear()
        if math.dist(q['cmd'],cmd)>1.e-7 or n.state!=q['state']:
            assert label in ('departure','C') and i==len(ss)-1,(label,i,n.reason,cmd,q['cmd'])
            break
    return n,cmd,ss,next(q for q in rows if q['event']=='end')

def drive(label,k,omit=None):
    saved,cmd,ss,end=prefix(label)
    n=deepcopy(saved)
    q=ss[-1];b=Plant(k,n.field,n.h,n.route,omit)
    b.x,b.y,b.yaw=n.pose
    b.gap=n.field.clear(b.x,b.y)-n.h['radius']
    b.odo=list(q['odom'][:3]);b.sensor=list(q['odom'])
    b.v,b.w=q['odom'][3:];b.ir,b.flags,b.ir_stamp=q['ir'],q['flags'],0.
    for w in ss[-len(b.kernels[0])-1:-1]:b.inputs.appendleft(w['cmd'])
    stamp=q['odom_stamp_ns']
    t0=q['control_s']
    track=[];docks={};held=None;released=None;first_forward=None;peak=None
    start_step=1
    lease=None
    if label=='watchdog':
        lease=Lease(n.h,lambda cmd:None)
        lease.beat=t0
        with patch('robot.clock',return_value=t0):
            assert lease.send(cmd,started=t0,odom=t0,bumper=t0,nav=n)==cmd
        # The terminal gap is observed. Exact brake time and subsequent
        # trajectory are unobserved. Use the first 40 ms poll beyond 260 ms.
        elapsed=end['course_s']-t0
        brake=math.ceil(.26/.04)*.04
        lease.beat=t0+brake
        lease.supervise(t0+brake)
        assert lease.output==ZERO and not lease.reason
        start_step=math.ceil(elapsed/DT)
        for j in range(1,start_step):
            b.advance(cmd if (j-1)*DT<brake else ZERO)
        cmd=ZERO
        # No sensor was delivered during the stall. A post-brake update
        # must be fresh before the first review.
    for j in range(start_step,7200):
        t=t0+j*DT
        b.advance(cmd)
        o,raw,bits,tag=b.sense(j,n.wanted_tag())
        if j%b.tape['length'] in b.odom_ticks:stamp=q['odom_stamp_ns']+round(j*DT*1e9)
        if lease and lease.pause:
            lease.beat=t
            held=lease.hold(t,n,t0+(stamp-q['odom_stamp_ns'])*1e-9,t0+b.ir_stamp,True)
            if not held:
                if lease.reason:break
                continue
        else:held=None
        state=n.state
        if prompt(n) and t-n.enter>=n.route['dwell_s'][n.leg['dock']]:n.departure=prompt(n)
        cmd=n.tick(t,o,raw,bits,b.hit,tag,ir_stamp=t0+b.ir_stamp,odom_stamp_ns=stamp,
                   odom_frames=q['odom_frames'],previous_cmd=cmd,watchdog=held)
        if held:
            with patch('robot.clock',return_value=t):
                cmd=lease.send(cmd,started=t,odom=t,bumper=t,nav=n)
            assert cmd==ZERO
            if (n.decision or {}).get('action')=='watchdog_verified':
                assert lease.release(held,t,t,t,True)
                released=round(t-t0,3)
        if first_forward is None and cmd[0]>0:first_forward=round(t-t0,3)
        if state!=n.state:
            track.append((round(t-t0,3),n.i+1,n.state,n.reason))
            if n.state=='dwell':
                docks[n.leg['dock']]=[math.dist((b.x,b.y),n.leg['to']),abs(math.degrees(wrap(b.yaw-n.angle)))]
            if n.i==9 and n.state=='drive' and n.return_pivot:peak=n.return_pivot['peak_m']
        n.events.clear()
        if b.hit or n.state in ('fault','done'):break
    for j in range(len(b.kernels[0])+3):b.advance(ZERO)
    done=(n.state=='done' and not b.hit and crossed(n.field,n.h,b.x,b.y)
        and abs(b.v)<.012 and abs(b.w)<.055 and list(docks)=={'C':[], 'departure':['C'], 'watchdog':['B','C']}[label]
        and all(d<=.018 and a<=4 for d,a in docks.values()))
    return dict(case=label,index=k,done=done,leg=n.i+1,state=n.state,reason=n.reason,contact=b.hit,
                min_gap_m=b.gap,first_forward_s=first_forward,verified_s=released,peak_m=peak,
                stops=docks,truth=[b.x,b.y,b.yaw],estimate=n.pose,trace=track)

if __name__=='__main__':
    results=[]
    for label in ('C','departure','watchdog'):
        for k in range(15,20):
            r=drive(label,k)
            print(label,k,r['done'],r['leg'],r['reason'],r['verified_s'],r['first_forward_s'],r['stops'],r['trace'][-3:],flush=True)
            results.append(r)
    (ROOT/'reports/finals433.json').write_text(json.dumps(results,indent=1))
    raise SystemExit(int(not all(r['done'] for r in results)))

