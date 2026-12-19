"""V4.6 local geometry from frozen V4.5 pre-decision state. See snapshots.py."""
from collections import deque
import json,math
from field import ROOT,setup
from navigation import Navigator
from straight import load_start
from survey import configure
from lane_check import drive
from replay import compare

path=ROOT/'evidence/blue40'

def initial(controller=Navigator):
    from snapshots import branch
    return branch('blue40')

def cases(seed):
    return [drive(seed,k,g,d,5,intrusion=m,response=a)
            for k in [1,2,3,4] for a in [1.,1.30] for g in [2.,4.,6.]
            for d in [-.008,0.,.008] for m in [.04,.05]]

if __name__=='__main__':
    seed=initial()
    rows=cases(seed)
    (ROOT/'reports/blue_geometry.json').write_text(json.dumps(rows,indent=2))
    (ROOT/'reports/blue_replay.json').write_text(json.dumps(compare(path/'robot.jsonl'),indent=2))
    print(len(rows),sum(r['success'] for r in rows),'flag cases',sum(bool(r['flag_frames']) for r in rows),
          'max IR',max(r['peak_ir'] for r in rows),'min gap',min(r['gap'] for r in rows))
    fail=[r for r in rows if not r['success']]
    if fail: print(fail[0])
    raise SystemExit(int(bool(fail)))

