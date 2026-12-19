"""Legacy sensitivity measurements are used only for avoidance thresholds."""
import json
from pathlib import Path
from statistics import median
from learned import digest

def load_start(folder):
    p=Path(folder)/'trial_start.json'
    if not p.is_file(): return None
    data=json.loads(p.read_bytes())
    if data.get('enabled') is False: return None
    refs=data['references']
    if (not refs or data['sha256']!=digest(refs) or any(len(r['ratios'])!=6 or
            not all(.2<=a<=2 for a in r['ratios']) for r in refs)):
        raise ValueError("Invalid avoidance channel gains")
    return dict(ratios=[median(row['ratios'][i] for row in refs) for i in range(6)])
