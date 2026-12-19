"""V3.8 final stop at Tag 1. Independent motion feedback after frame 4478."""
import json
from field import ROOT
from corner_check import initial,drive_leg
from replay import compare

if __name__=='__main__':
    seed=initial('bend38')
    assert seed[0].corner_plan['merge']
    cases=[drive_leg(seed,k,d,g,distance=.32) for k in (1,2,3,4)
           for d in (0.,.02,.04) for g in (1.,1.05)]
    checks=[drive_leg(seed,2,.02,1.,blind=True),drive_leg(seed,2,.02,1.,blocked=True)]
    (ROOT/'reports/bend_geometry.json').write_text(json.dumps(dict(cases=cases,guards=checks),indent=2))
    replay=compare(ROOT/'evidence/bend38/robot.jsonl')
    replay['plan']=seed[0].corner_plan
    (ROOT/'reports/bend_replay.json').write_text(json.dumps(replay,indent=2))
    print(sum(q['success'] for q in cases),'/',len(cases),seed[0].corner_plan)
    for q in checks: print('guard',q['state'],q['reason'],q['min_gap_m'])
    for q in cases:
        if not q['success']: print(q)
    assert all(q['state']=='replan' and not q['success'] and q['min_gap_m']>0 for q in checks)
    assert all(q['success'] for q in cases)

