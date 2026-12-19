"""Audit the fixed validation matrix without selecting successful cases."""
import json
from math import pi, degrees
from field import ROOT, setup, crossed, wrap
from empirical import model

REPORT=ROOT/'reports'

def read(name):
    return json.loads((REPORT/name).read_bytes())


def audit():
    f,h,route=setup()
    ids=[p['run'] for p in model()['profiles']]
    assert len(ids)==len(set(ids))==20
    summary=[]
    for suffix,modes in [('both',['trial','survey']),('race',['race']),
                         ('both_no5',['trial','survey']),('race_no5',['race']),
                         ('trial_no5leg11',['trial']),('trial_no5leg14',['trial'])]:
        rows=read('empirical420_current_all_'+suffix+'.json')
        assert len(rows)==20*len(modes)
        for mode in modes:
            group=[d for d in rows if d['mode']==mode]
            assert [q['run'] for q in group]==ids
            omit=group[0]['omit']
            for d in group:
                assert d['result']=='done' and d['leg']==14 and d['omit']==omit
                assert not d['contact'] and d['minimum_gap']>0 and d['stationary']
                assert list(d['docks'])==list(d['waits'])==['A','B','C']
                for k,(distance,angle) in d['docks'].items():
                    assert distance<=.018 and angle<=4.
                    assert mode=='survey' or d['waits'][k]+1.e-8>=route['dwell_s'][k]
                x,y,a=d['final_truth']
                assert crossed(f,h,x,y) and abs(x)<=.055 and abs(degrees(wrap(a+pi/2)))<=2.
                assert d['wheel_tail']['loss'] is None
                assert [v['station'] for v in d['wheel_tail']['returns']]==['B','C']
                for leg in ('11','14'):
                    hidden=omit in ('5','5leg'+leg)
                    assert (d['exit_fixes'][leg]==0)==hidden
                if omit=='5':
                    assert not d['exposures'].get('5')
                    assert d['wheel_tail']['odometry_legs']==[11,14]
                    assert d['stop']['support_m']>=4.98
                if mode=='race':assert d['profile_run']!=d['run']
            item=dict(mode=mode,omit=omit,n=len(group),passed=sum(q['result']=='done' for q in group),
                      held_out=sum(q['part']=='test' for q in group),
                      max_mm={k:round(1000*max(q['docks'][k][0] for q in group),3) for k in 'ABC'},
                      max_abs_finish_x_mm=round(1000*max(abs(q['final_truth'][0]) for q in group),3),
                      min_rear_margin_mm=round(1000*min(f.tape[0][1]-q['final_truth'][1]-h['radius'] for q in group),3),
                      min_gap_mm=round(1000*min(q['minimum_gap'] for q in group),3))
            summary.append(item)
            print(item)
    negative=read('empirical420_current_test_trial_no3leg8.json')
    assert [r['run'] for r in negative]==ids[-5:]
    assert all(r['result']=='timeout' and r['stop']['state']=='replan' and r['stationary'] and r['leg']==8 and not r['contact']
               and not r['wheel_tail'] and r['reason']=='moving view needs confirmation'
               and r['stop']['command']==[0.,0.] and r['stop']['fixes']==0
               and 0<r['stop']['travel_m']<=2*h['radius'] for r in negative)
    restored=read('empirical420_current_test_trial_no3return.json')
    assert [r['run'] for r in restored]==ids[-5:]
    for r in restored:
        assert r['result']=='done' and r['stationary'] and r['leg']==14 and not r['contact'] and r['minimum_gap']>0
        assert any(q[1:4]==[8,'replan','junction exit tag not confirmed'] for q in r['trace'])
        assert list(r['docks'])==list(r['waits'])==['A','B','C']
        assert all(d<=.018 and a<=4. and r['waits'][k]>=route['dwell_s'][k] for k,(d,a) in r['docks'].items())
        x,y,a=r['final_truth']
        assert crossed(f,h,x,y) and abs(x)<=.055 and abs(degrees(wrap(a+pi/2)))<=2.
    report=dict(full_course=summary,restored_tag3=len(restored),stationary_retries_at_test_limit=len(negative),unique_responses=len(ids))
    (REPORT/'summary420.json').write_text(json.dumps(report,indent=2),encoding='utf8')

if __name__=='__main__':
    audit()

