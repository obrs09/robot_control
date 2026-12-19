"""Offline geometry-based survey comparison, including stops under blockage."""
from simulate import drive
from field import ROOT
import json
from unittest.mock import patch
from survey import configure

def slow(h,r,p):
    r.pop('survey_cruise_mps',None)
    configure(h,r,p)

def main():
    report={}
    with patch('survey.configure',slow):
        report['old_speed']=drive(trial=True,survey=True)
    for label in ['normal','left','right','weak','blocked','pinch','blind']+list(range(1,9)):
        k=label if isinstance(label,int) else 0
        d=drive(k,'normal' if k else label,trial=True,survey=True)
        report[str(label)]=d
        print(label,d['result'],d['leg'],d['reason'],d['t'],d['min_gap'],flush=True)
    (ROOT/'reports/survey410.json').write_text(json.dumps(report,indent=2),encoding='utf8')
    assert report['normal']['t']<report['old_speed']['t']
    for name,d in report.items():
        assert d['result']==('fault' if name in ('blocked','pinch','blind') else 'done'),name
        assert d['stationary'] and not d['contact'] and d['min_gap']>0,name
if __name__=='__main__':main()
