"""Exercise contact at three fixed planes. This fixture is separate from course scoring."""
from math import cos,sin,hypot
from unittest.mock import patch
from types import SimpleNamespace
from field import setup,ROOT
from empirical import drive,Plant
from navigation import Navigator
from recovery import TouchInput,BACK,ZERO
import json

def check(index=19):
    f,h,route=setup()
    planes=[]
    for item in route['legs']:
        if 'dock' not in item:continue
        c,s=cos(item['angle']),sin(item['angle'])
        x,y=item['to']
        # A test fixture touching the bumper 12 mm before the taught centre.
        planes.append((item['dock'],x+c*(h['radius']-.012),y+s*(h['radius']-.012),c,s))
    switch=TouchInput()
    actual=SimpleNamespace(output=ZERO,reason='')
    def send(cmd):actual.output=cmd
    def halt(reason):raise AssertionError(reason)
    actual.send=send
    actual.halt=halt
    sense0,tick0=Plant.sense,Navigator.tick
    events=[]
    separations=[]
    def sense(bot,k,wanted):
        obs=sense0(bot,k,wanted)
        actual.x,actual.y=bot.x,bot.y
        if k%bot.tape['length'] in bot.ir_ticks:
            actual.down=next((name for name,x,y,c,s in planes
                                if abs((bot.x-x)*s-(bot.y-y)*c)<.16
                                and 0<=(x-bot.x)*c+(y-bot.y)*s<=h['radius']),None)
            actual.changed=True
        return obs
    def tick(n,t,odom,ir,flags,hit,tag,**kw):
        if getattr(actual,'changed',False):
            switch.update('both' if actual.down else None,True,actual,n,odom,0.)
            actual.changed=False
        old=n.state
        contact=n.station_contact
        dock=n.leg.get('dock')
        cmd=tick0(n,t,odom,ir,flags,hit,tag,touch=switch.take(),**kw)
        if contact and n.state=='turn':
            assert old in ('dock_ready','dock_clear') and not actual.down
            assert .018<=contact['space_m']<=contact['backed']<=contact['plan']['limit_m']
            separations.append(dict(dock=dock,release_m=contact['release_m'],
                                    backed_m=contact['backed'],space_m=contact['space_m']))
        if n.state!=old:
            events.append(dict(t=t,leg=n.i+1,state=n.state,reason=n.reason,pressed=actual.down,
                               x=actual.x,y=actual.y))
        if n.state in ('dock_wait','dock_brake','dock_clear'):assert cmd==ZERO
        if actual.down:assert cmd in (ZERO,BACK)
        if cmd==BACK:assert n.state in ('dock_back','dock_space')
        actual.output=cmd
        return cmd
    with patch.object(Plant,'sense',sense),patch.object(Navigator,'tick',tick):
        r=drive(index,mode='survey',trace=True)
    # The score harness requires normal metric dwell, not a switch event.
    # Report switch departures separately without assigning a passing score.
    waits=[e for e in events if e['state']=='dock_wait']
    departs=[e for e in events if e['state']=='turn' and e['leg'] in (5,10,13)]
    report=dict(profile=index,fixture='bumper planes 12 mm before nominal stop',waits=waits,
                departures=departs,terminal=events[-1],wall_hit=r['contact'],events=events)
    report['separations']=separations
    print(index,separations,events[-1])
    assert [s['dock'] for s in separations]==['A','B','C']
    assert len(waits)==len(departs)==3
    for w,d in zip(waits,departs):
        assert d['t']-w['t']>=route['dwell_s'][w['pressed']] and not d['pressed']
    assert not r['contact'] and events[-1]['state']=='done' and r['stationary']
    return report

if __name__=='__main__':
    rows=[check(k) for k in range(15,20)]
    (ROOT/'reports/station435.json').write_text(json.dumps(rows,indent=1))

