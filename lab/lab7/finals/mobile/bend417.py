"""Dec 8 handoff: exact recorded prefix, then independent branches.
The estimated initial pose is a hypothesis, not ground truth. A separate
fault injection holds ONE side warning to test the controller handoff.
"""
from copy import deepcopy
from pathlib import Path
from unittest.mock import patch
import json,math
from field import ROOT,setup
from field416 import response
from straight import load_start
from panels import load
from closing import ClosingWall
from navigation import Navigator
from survey import configure
from snapshots import step
import empirical as sim

FOLDER=ROOT/'evidence'/'field416'
RUN='20261208-154507-1fbe1886'

def incident():
    rows=[r for r in map(json.loads,(FOLDER/'robot.jsonl').read_bytes().splitlines()) if r['event']=='sample']
    f,h,r=setup(FOLDER/'config')
    prior=load_start(FOLDER/'config')
    configure(h,r,prior)
    n=Navigator(f,h,r,straight=prior,trial=True,panels=load(FOLDER/'config'))
    for i,row in enumerate(rows):
        if i==1397:break
        cmd=step(n,row)
        assert math.dist(cmd,row['cmd'])<1.e-7 and n.state==row['state'],i
        n.events.clear()
    return rows,n

def build(rows):
    p,tape=response(rows)
    p['run']=RUN
    initial=[r['tag'] for r in rows if r['tag'] and r['control_s']<1.0]
    for j,obs in enumerate(initial):
        tape['vision']['1'][j][2]=math.hypot(*obs[1:3])-p['initial_range']
    return p,tape

def branch(rows,seed,held=False,legacy=False):
    n=deepcopy(seed)
    i=1397
    q=rows[i]
    bot=sim.Plant(len(sim.model()['profiles'])-1,n.field,n.h,n.route)
    bot.x,bot.y,bot.yaw=q['pose']
    bot.gap=n.field.clear(bot.x,bot.y)-n.h['radius']
    bot.odo=list(q['odom'][:3])
    bot.sensor=list(q['odom'])
    bot.v,bot.w=q['odom'][3:]
    bot.ir,bot.flags,bot.ir_stamp=q['ir'],q['flags'],q['ir_stamp']
    bot.events['4']=sum(1 for row in rows[:i] if row['leg']==2 and row['tag'] and row['state']=='drive')
    for row in rows[i-len(bot.kernels[0]):i]:
        bot.inputs.appendleft(row['cmd'])
    cmd=step(n,q)
    first=dict(cmd=cmd,decision=n.decision,errors=n.errors())
    bot.advance(cmd)
    transitions=[]
    worst=0.
    for k in range(1,1201):
        t=q['control_s']+k*sim.DT
        o,ir,flags,tag=bot.sense(i+k,n.leg.get('tag'))
        if held=='recorded' and n.i==1 and i+k<len(rows):
            # An open-loop input test for a single receiver, with all other
            # sensors still geometric. This is not a forecast of reflection.
            ir,flags=ir[:],flags[:]
            ir[5]=rows[i+k]['ir'][5]
            flags[5]=rows[i+k]['flags'][5]
        elif held is True and n.i==1:
            # Stuck-side fault, not a geometric prediction. Never override
            # another channel or reduce the incident-side reading.
            ir,flags=ir[:],flags[:]
            ir[5]=max(ir[5],q['ir'][5])
            flags[5]=True
        old=n.state
        cmd=n.tick(t,o,ir,flags,bot.hit,tag,ir_stamp=q['control_s']+bot.ir_stamp-i*sim.DT)
        if old!=n.state:transitions.append([round(t,3),n.i+1,n.state,n.reason])
        if n.i==1:worst=max(worst,abs(n.errors()[1]))
        bot.advance(cmd)
        if bot.hit or n.state=='fault' or n.i==2 and n.leg_fixes>=3 and n.travel>=n.h['radius']:break
    ok=n.i==2 and n.leg_fixes>=3 and n.travel>=n.h['radius'] and n.state=='drive' and not bot.hit
    return dict(legacy=legacy,held=held,spin=bot.turn,first=first,transitions=transitions,
                success=ok,reason=n.reason,leg=n.i+1,tag6_fixes=n.leg_fixes if n.i==2 else 0,
                max_abs_cross_m=worst,min_gap_m=bot.gap,contact=bot.hit,pose=n.pose,
                simulated_pose=[bot.x,bot.y,bot.yaw])

def main():
    rows,n=incident()
    p,tape=build(rows)
    base=sim.model()
    rec=sim.recording
    tests=[]
    full=[]
    for spin in base['spin_ratios']:
        m=dict(base,profiles=base['profiles']+[p],spin_ratios=[spin])
        with patch.object(sim,'model',lambda:m),patch.object(sim,'recording',lambda k:tape if k==RUN else rec(k)):
            for held in (False,True,'recorded'):
                with patch.object(ClosingWall,'approach',lambda *args:None):
                    tests.append(branch(rows,n,held,True))
                tests.append(branch(rows,n,held))
                for d in tests[-2:]:print('branch',d['legacy'],held,d['success'],d['reason'],d['min_gap_m'],d['transitions'][-2:])
            for omit in (None,'5'):
                d=sim.drive(len(base['profiles']),'survey',omit=omit,trace=True)
                print('from X',spin,omit,d['result'],d['leg'],d['reason'])
                full.append(dict(d,spin=spin))
    out=dict(run=RUN,prefix_samples=1397,recorded_cmd=rows[1397]['cmd'],recorded_fault=rows[-1]['errors'],
             profile=p,branches=tests,from_X=full)
    (ROOT/'reports'/'bend417.json').write_text(json.dumps(out,indent=1),encoding='utf8')
    assert all(r['success'] for r in tests if not r['legacy'])
    assert all(r['result']=='done' for r in full)

if __name__=='__main__':main()
