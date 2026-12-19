"""Summarize new 6D rehearsal checks without pooling them with 6C experiments."""
import json
from pathlib import Path
import sys


def summarize(root):
    trials = []
    for scenario in ('static_lift', 'orbit_lift', 'safety'):
        path = root / scenario / 'result.json'
        value = json.loads(path.read_text()) if path.exists() else {}
        checks = value.get('checks', {})
        trials.append(dict(scenario=scenario, source=str(path.relative_to(root)),
            success=value.get('success') is True and bool(checks) and all(checks.values()),
            checks_passed=sum(v is True for v in checks.values()), checks_total=len(checks),
            headless=value.get('headless') is True,
            viewer_free=value.get('resources', {}).get('viewer_process_seen') is False,
            cleaned=value.get('cleanup_survivors') == [],
            spot=value.get('phases', {}).get(scenario, {}).get('spot_m'),
            source_loss_stop_wall_sec=value.get('stop_response_wall_sec')))
    result = dict(kind='stage_6d_demonstration_rehearsal', formal_comparison=False,
        trials=trials, completed=sum((root/t['source']).exists() for t in trials),
        checks_passed=sum(t['checks_passed'] for t in trials),
        checks_total=sum(t['checks_total'] for t in trials),
        success=all(t['success'] and t['headless'] and t['viewer_free'] and t['cleaned'] for t in trials))
    (root / 'summary.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))
    return result


if __name__ == '__main__':
    raise SystemExit(0 if summarize(Path(sys.argv[1]).resolve())['success'] else 1)
