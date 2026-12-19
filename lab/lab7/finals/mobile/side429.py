"""Replay to first different command; continue with geometry-generated feedback only."""
import json
from copy import deepcopy
from math import cos,sin,pi,dist,hypot,radians
from bisect import bisect_left
from field import ROOT,setup,wrap
from navigation import Navigator
from empirical import Plant,DT
from decisions424 import sample
from survey import configure
from straight import load_start
from panels import load
from recovery import TouchInput
from robot import Lease

p=ROOT/'evidence/field428'
rows=[json.loads(s) for s in (p/'robot.jsonl').read_bytes().splitlines()]
ss=[r for r in rows if r['event']=='sample']
hit=next(r for r in rows if r['event']=='contact')
def build():
    f,h,r=setup(p/'config')
    prior=load_start(p/'config')
    configure(h,r,prior)
    return Navigator(f,h,r,straight=prior,trial=True,panels=load(p/'config'))

def seed():
    n=build()
    cmd=None
    for i,q in enumerate(ss):
        cmd=sample(n,q,cmd)
        if dist(cmd,q['cmd'])>1e-7:return n,cmd,i
        n.events.clear()
    raise AssertionError('no response to recorded side wall')

def impact(offset_s=0.,side='right'):
    # Reconstruct the old terminal situation independently of the new branch.
    # No counterfactual driving beyond the first changed motor command.
    import types
    q=ss[-1]
    ti=TouchInput()
    last=None
    for w in ss[-20:]:
        if w['odom_stamp_ns']!=last:
            ti.odometry(w['odom_stamp_ns'],w['odom_frames'],w['odom'],w['cmd'])
        last=w['odom_stamp_ns']
    # The callback logged the bumper timestamp and latest odometry age but
    # omitted the latter's source timestamp. Estimate it from the 10 Hz
    # source cadence; also test sensitivity to +/- 2.5 ms separately.
    stamp=last+round(1e9*(.100+offset_s))
    ti.odometry(stamp,q['odom_frames'],hit['odom'],q['cmd'])
    sent=[]
    lease=Lease(setup(p/'config')[1],sent.append)
    lease.output=tuple(q['cmd'])
    nav=types.SimpleNamespace(leg={},state='drive',relief=None)
    ti.update(side,True,lease,nav,hit['odom'],hit['odom_age'])
    return ti,lease,sent

def contact_pose(n,odom):
    angle=hit['pose'][2]-hit['odom'][2]
    dx=odom[0]-hit['odom'][0];dy=odom[1]-hit['odom'][1]
    wall=hit['pose'][1]+n.field.ray(*hit['pose'][:2],0.,1.)
    return (hit['pose'][0]+dx*cos(angle)-dy*sin(angle),
            wall-n.h['radius']+dx*sin(angle)+dy*cos(angle),wrap(odom[2]+angle))

def local_light(b,n,i):
    # Local right-wall reflectance along the measured stretch under the
    # contact hypothesis. No future timestamp selects a sensor reading.
    # Transfer the response to a new pose using the identified range exponent.
    # Sensor mount assumed on the circular rim along its configured ray.
    def gap(p,j):
        a=p[2]+radians(n.h['ir_angles'][j])
        return max(.001,n.field.ray(*p[:2],cos(a),sin(a))-n.h['radius'])
    ref=[]
    for row in ss[i:]+[dict(odom=hit['odom'],ir=hit['raw'])]:
        p=contact_pose(n,row['odom'])
        ref.append((-p[0],row['ir'],[gap(p,j) for j in (4,5)]))
    ref.sort(key=lambda w:w[0]);xs=[q[0] for q in ref]
    generic=b.light
    def read():
        raw,bits=generic()
        if xs[0]<=-b.x<=xs[-1]:
            idx=bisect_left(xs,-b.x)
            if idx and -b.x-xs[idx-1]<xs[idx]+b.x:idx-=1
            _,source,gaps=ref[idx]
            for k,j in enumerate((4,5)):
                base=n.h['ir_baseline'][j]
                pred=base+(source[j]-base)*(gaps[k]/gap((b.x,b.y,b.yaw),j))**b.irpower
                raw[j]=min(4095,max(raw[j],round(pred)))
                bits[j]=b.thresholds[j] is not None and raw[j]>=b.thresholds[j]
        return raw,bits
    b.light=read

def continue_fixed(seed,k,anchored=True,reflect=False):
    n,cmd,i=seed;n=deepcopy(n);q=ss[i]
    b=Plant(k,n.field,n.h,n.route)
    b.x,b.y,b.yaw=q['pose']
    r=n.h['radius']
    if anchored:
        # A hypothesis: the continuous right-hand wall caused the bumper
        # event. Translate the recorded odometry backwards from disc contact.
        # Neither switch locates the exact contact point or body heading.
        b.x,b.y,b.yaw=contact_pose(n,q['odom'])
        if reflect:local_light(b,n,i)
    comparison_y=b.y
    b.gap=n.field.clear(b.x,b.y)-r
    initial_gap=b.gap
    b.odo=list(q['odom'][:3]);b.sensor=list(q['odom'])
    b.v,b.w=q['odom'][3:];b.ir,b.flags,b.ir_stamp=q['ir'],q['flags'],0.
    for row in ss[max(0,i-len(b.kernels[0])):i]:b.inputs.appendleft(row['cmd'])
    stamp=q['odom_stamp_ns'];max_away=0.;actions={};shifts=[];progress=0.
    sx=b.x; before_turn=0.;strong_frames=0
    for step in range(1,1001):
        b.advance(cmd);o,ir,bits,tag=b.sense(step,n.wanted_tag())
        if step%b.tape['length'] in b.odom_ticks:stamp=q['odom_stamp_ns']+round(step*DT*1e9)
        cmd=n.tick(q['control_s']+step*DT,o,ir,bits,b.hit,tag,ir_stamp=q['control_s']+b.ir_stamp,
                   odom_stamp_ns=stamp,odom_frames=q['odom_frames'],previous_cmd=cmd)
        progress=max(progress,sx-b.x);max_away=max(max_away,comparison_y-b.y)
        if n.i==1:before_turn=max(before_turn,comparison_y-b.y);strong_frames+=int(bits[5])
        action=(n.decision or {}).get('action',n.state);actions[action]=actions.get(action,0)+1
        if action=='wheel_side_departure':shifts.append(n.decision['shifted_m'])
        if b.hit or n.state=='fault' or n.i>1 and n.leg_fixes and n.travel>.10:break
    return dict(placement='wall_contact' if anchored else 'camera_pose',index=k,
                initial_gap_m=initial_gap,min_gap_m=b.gap,max_away_m=max_away,
                reflection_model=reflect,before_turn_away_m=before_turn,strong_ticks=strong_frames,
                progress_m=progress,hit=b.hit,leg=n.i+1,state=n.state,reason=n.reason,
                wheel_departure_m=max(shifts,default=0.),actions=actions)

def check():
    seed0=seed()
    n,cmd,i=seed0
    ti,lease,sent=impact()
    results=[continue_fixed(seed0,k,anchored) for anchored in (True,False) for k in range(15,20)]
    results+=[continue_fixed(seed0,k,True,True) for k in range(15,20)]
    out=dict(run=p.name,source='20261209-160256-935bb57e',sample=i+1,t=ss[i]['control_s'],
             old=ss[i]['cmd'],new=cmd,decision=n.decision,impact=hit,
             impact_reconstructed=dict(pending=ti.pending,latched=lease.reason,sent=sent,proof=ti.speed_proof),
             local_branches=results)
    (ROOT/'reports/side429.json').write_text(json.dumps(out,indent=2))
    for r in results:print({key:r[key] for key in ('placement','index','initial_gap_m','min_gap_m','max_away_m','state','reason','leg','progress_m','hit')})
    print(out['impact_reconstructed'])
    return out
if __name__=='__main__':check()

