"""December 8 incident. Recorded-input diagnostics and separate plant transfer."""
from collections import defaultdict
from math import hypot, atan2
from statistics import median
import json
from unittest.mock import patch
from field import setup,ROOT
from panels import load
from straight import load_start
from survey import configure
from snapshots import step
from navigation import Navigator
import recovery
import empirical as sim
from identify import fit_response,unique,gradients,REPORT

folder=ROOT/'evidence'/'field415'
name='20261208-152926-0d7f6990'

def samples():
    return [q for q in map(json.loads,(folder/'robot.jsonl').read_bytes().splitlines()) if q['event']=='sample']

def make():
    f,h,r=setup(folder/'config')
    prior=load_start(folder/'config')
    configure(h,r,prior)
    return Navigator(f,h,r,trial=True,straight=prior,panels=load(folder/'config'))

def inspect(rows):
    n=make()
    first=arc=brake=None
    for i,q in enumerate(rows,1):
        cmd=step(n,q)
        if first is None and (n.state!=q['state'] or any(abs(u-v)>1.e-7 for u,v in zip(cmd,q['cmd']))):
            first=dict(sample=i,t=n.time,cmd=cmd,recorded=q['cmd'])
        if brake is None and n.state=='settle':
            brake=dict(t=n.time,forward_odom=n.prev[0],launch_m=n.launch_adjustment)
        if arc is None and n.decision and n.decision.get('action')=='closing_wall':
            arc=dict(sample=i,t=n.time,cmd=cmd,recorded=q['cmd'],decision=n.decision)
    return n,dict(samples=len(rows),first_change=first,forced_history_brake=brake,forced_history_arc=arc,
                end_state=n.state,rollback=recovery.rollback_plan(n),
                filter_tag4_shift_m=n.filter.X[7],original_tag4_shift_m=rows[-1]['visual_params'][4],
                last_ir=rows[-1]['ir'],touch=rows[-1]['touch'])

def response(samples):
    rows=[[r['control_s'],r['leg'],r['state'],r['cmd'],r['odom'],r['ir'],r['flags'],r.get('tag'),
           r.get('camera_xyz'),r['odom_stamp_ns'],r['ir_stamp'],r['odom_rx_s'],r.get('touch')] for r in samples]
    kers,_=fit_response(rows)
    g,tapes,_,angles=gradients(rows,defaultdict(list))
    start=next(q[0] for q in rows if q[3][0]>0)
    stationary=[r[7] for r in rows if r[0]<start and r[7] and r[7][0]=='3']
    stamps=unique(rows,9)
    prof=dict(run=name,part='dec8',kernels=kers,range_per_wheel=g,axis_bias=angles,
            velocity_step=[median(abs(r[4][j]) for r in stamps if 0<abs(r[4][j])<limit) for j,limit in ((3,.02),(4,.18))],
            initial_bearing=median(atan2(obs[2],obs[1]) for obs in stationary),
            initial_range=median(hypot(*obs[1:3]) for obs in stationary))
    tape=dict(vision=tapes,quiet=[r[5] for r in unique(rows,10) if r[0]<start],
            odom_ticks=[i for i,r in enumerate(rows) if not i or r[9]!=rows[i-1][9]],
            ir_ticks=[i for i,r in enumerate(rows) if not i or r[10]!=rows[i-1][10]],length=len(rows))
    return prof,tape

def main():
    rows=samples()
    n,report=inspect(rows)
    prof,tape=response(rows)
    m=sim.model()
    i=len(m['profiles'])
    recording=sim.recording
    results=[]
    # Keep the original training data and angular closure samples. The incident
    # only supplies the plant response, starting observation and tags 3 and 4.
    # At rest, use the measured start scatter. Moving-frame residuals are
    # not representative of stationary exposures at the initial X.
    initial=[r['tag'] for r in rows if r['tag'] and r['control_s']<1.0]
    for j,obs in enumerate(initial):
        tape['vision']['1'][j][2]=hypot(*obs[1:3])-prof['initial_range']
    for spin in m['spin_ratios']:
        temp=dict(m,profiles=m['profiles']+[prof],spin_ratios=[spin])
        with patch.object(sim,'model',lambda:temp),patch.object(sim,'recording',lambda p:tape if p==name else recording(p)):
            for omit in (None,'5'):
                d=sim.drive(i,'survey',omit=omit,trace=True)
                results.append(dict(d,spin=spin))
                print(spin,omit,d['result'],d['leg'],d['reason'],d['docks'],d['minimum_gap'])
    (REPORT/'incident416.json').write_text(json.dumps(dict(replay=report,profile=prof,simulated=results),indent=1),encoding='utf8')
    print(report)

if __name__=='__main__':main()
