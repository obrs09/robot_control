"""Audit completed on-disk evidence independently of the ROS experiment loop."""
import argparse
import csv
from collections import Counter
import json
from pathlib import Path
import re


def main():
    parser=argparse.ArgumentParser(); parser.add_argument('run')
    args=parser.parse_args(); run=Path(args.run).resolve()
    suite=json.loads((run/'suite.json').read_text())
    state=json.loads((run/'run.json').read_text())
    summary=json.loads((run/'summary.json').read_text())
    checks={}
    def check(name,value):
        checks[name]=bool(value)
        print(name+': '+('PASS' if value else 'FAIL'))
    expected=Counter({c['name']:suite['repeats'] for c in suite['cases']})
    actual=Counter()
    results=[]
    for path in sorted((run/'trials').glob('*/result.json')):
        result=json.loads(path.read_text()); results.append(result)
        actual[result['case']['name']]+=1
        with (path.parent/'samples.csv').open() as file: rows=list(csv.DictReader(file))
        active=[r for r in rows if r['phase'] in ('navigation','injected')]
        timed=[r for r in active if r['beam_deg']]
        check(path.parent.name+'_recording_complete',len(active)==result.get('metrics',{}).get('samples') and len(active)>10)
        check(path.parent.name+'_time_alignment',bool(timed) and all(.075<=float(r['sim'])-float(r['truth_sim'])<.25 for r in timed))
        check(path.parent.name+'_no_hidden_viewers',not result.get('metrics',{}).get('viewer_process_seen',True))
        check(path.parent.name+'_clean_shutdown',result.get('cleanup_survivors')==[])
        check(path.parent.name+'_all_acceptance_checks',result['success'] and all(result['checks'].values()))
    check('all_configured_repeats_present',actual==expected)
    check('batch_completed',state['state']=='completed')
    check('summary_counts_match',summary['finished']==len(results) and summary['passed']==sum(r['success'] for r in results))
    check('source_and_environment_recorded',bool(json.loads((run/'environment.json').read_text()).get('source_sha256')))
    check('html_links_resolve',all((run/link).exists() for link in re.findall(r'href="([^"]+)"',(run/'summary.html').read_text())))
    check('plots_exist',all((run/name).stat().st_size>1000 for name in ('overview.png','trajectories.png')))
    audit={'success':all(checks.values()),'passed':sum(checks.values()),'failed':sum(not v for v in checks.values()),'checks':checks}
    (run/'audit.json').write_text(json.dumps(audit,indent=2))
    print(json.dumps({k:audit[k] for k in ('success','passed','failed')}))
    raise SystemExit(0 if audit['success'] else 1)


if __name__=='__main__': main()
