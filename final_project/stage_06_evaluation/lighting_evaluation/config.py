import math
from pathlib import Path
import yaml

ROOT = Path(__file__).resolve().parents[1]
PROJECT = ROOT.parent
KINDS = {'clear', 'static', 'dynamic', 'lift', 'blocked', 'tag_loss', 'scan_loss', 'takeover', 'emergency'}


def load_suite(path=None, cases=None, repeats=None):
    data = yaml.safe_load(Path(path or ROOT/'config/suite.yaml').read_text())
    count = int(repeats if repeats is not None else data['repeats'])
    if not 1 <= count <= 20:
        raise ValueError('Repeats must be 1 through 20')
    selected = set(cases.split(',')) if cases else None
    expanded, names = [], set()
    for entry in data['cases']:
        c = {**data['defaults'], **entry}
        if c['name'] in names or not c['name'].replace('_', '').isalnum() or c['kind'] not in KINDS:
            raise ValueError('Invalid or duplicate scenario: '+str(c))
        names.add(c['name'])
        for k in ('radius', 'speed', 'angle', 'timeout', 'min_clearance', 'max_front_deg', 'max_beam_deg'):
            if not math.isfinite(float(c[k])):
                raise ValueError('Nonfinite parameter '+k)
        if not (1.5 <= c['radius'] <= 3.5 and .04 <= c['speed'] <= .20 and 5 <= c['angle'] <= 60):
            raise ValueError('Request outside stage 5B limits')
        initial = math.degrees(math.atan2(-1.4, 3.0))
        if c['direction'] not in (-1, 1) or abs(initial+c['direction']*c['angle']) > 40:
            raise ValueError('Endpoint would leave the tag front sector')
        if not 10 <= c['timeout'] <= 240 or not 0 <= c.get('lift', .25) <= .35:
            raise ValueError('Invalid time or lift limit')
        if selected is None or c['name'] in selected:
            expanded.append(c)
    if selected and selected-names:
        raise ValueError('Unknown cases: '+', '.join(sorted(selected-names)))
    if not expanded:
        raise ValueError('No scenarios selected')
    return {'version': data['version'], 'repeats': count, 'cases': expanded}
