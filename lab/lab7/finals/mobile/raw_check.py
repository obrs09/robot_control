"""Scoring on RAW, held-back recorded observations, independent of synthetic plant."""
from bisect import bisect_right
from collections import Counter,defaultdict
from math import hypot,cos,sin,dist
from statistics import median
import json
from empirical import model,drive
from field import setup,ROOT
from identify import DATA,REPORT,load,stats
from panels import load as calibration,normalize
from navigation import camera_observation

def check(p):
    rows=load(DATA/(p['run']+'.gz'))
    times=[r[11] for r in rows]
    f,h,r=setup()
    tables=calibration()
    assert p['run'] not in tables['source']
    groups=defaultdict(list)
    for row in rows:
        t,leg,state,cmd,o,ir,flags,tag,xyz,*_=row
        if not tag or state!='drive' or not xyz:continue
        key,_,_,age=tag
        if not 0<=age<=.38:continue
        obs=camera_observation(h,key,xyz,age)
        if obs is None:continue
        # Fixed tag in odometry coordinates should remain in one place
        # throughout an approach. No absolute map or simulated truth used.
        i=bisect_right(times,t-age)-1
        if i<0:continue
        x,y,a=rows[i][4][:3]
        def point(z):
            _,u,v,_=z
            return x+u*cos(a)-v*sin(a),y+u*sin(a)+v*cos(a)
        groups[leg,key].append((t,(x,y),point(obs),point(normalize(obs,tables,h))))
    results=[]
    for (leg,key),samples in groups.items():
        if len(samples)<3:continue
        third=len(samples)//3
        def spread(index):
            x,y=map(median,zip(*(q[index] for q in samples)))
            return median(dist(q[index],(x,y)) for q in samples)
        def drift(index):
            x,y=map(median,zip(*(q[index] for q in samples[:third])))
            u,v=map(median,zip(*(q[index] for q in samples[-third:])))
            return hypot(x-u,y-v)
        results.append(dict(run=p['run'],leg=leg,key=key,n=len(samples),wheel_baseline=drift(1),
                            raw_spread=spread(2),corrected_spread=spread(3),raw_drift=drift(2),
                            corrected_drift=drift(3),gaps_s=stats(b[0]-a[0] for a,b in zip(samples,samples[1:]))))
    return results

def main():
    profiles=model()['profiles']
    rows=[v for q in profiles if q['part']=='test' for v in check(q)]
    long=[x for x in rows if x['wheel_baseline']>.70]
    metrics={key:stats(row[key] for row in long) for key in ('raw_spread','corrected_spread','raw_drift','corrected_drift')}
    print('raw held-out',len(long),{key:round(q['median']*1000,2) for key,q in metrics.items()})
    print('worse',[(x['run'],x['leg']) for x in long if x['corrected_drift']>x['raw_drift']])
    blind=[drive(i,'trial',omit='5') for i,q in enumerate(profiles) if q['part']=='test']
    print('Without tag 5',Counter((r['leg'],r['result'],r['reason']) for r in blind))
    assert all(q['stationary'] and not q['contact'] and not q['exposures'].get('5') for q in blind)
    report=dict(comparison=rows,metrics=metrics,eligible=len(long),
                improved=sum(r['corrected_drift']<r['raw_drift'] for r in long),no_tag5=blind)
    (REPORT/'raw415.json').write_text(json.dumps(report,indent=2),encoding='utf8')
if __name__=='__main__':main()
