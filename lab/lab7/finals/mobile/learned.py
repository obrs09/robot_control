"""Only reusable hardware parameters cross the trial -> race boundary."""
import hashlib
import json
import math
from pathlib import Path
from statistics import median
import os
import tempfile


def fingerprint(hw):
    keys=('host','radius','optical_yaw_trim_deg','range_scale',
          'distance_gain','yaw_gain','base_from_camera')
    raw=json.dumps({k:hw[k] for k in keys},sort_keys=True).encode()
    return hashlib.sha256(raw).hexdigest()


def digest(data):
    return hashlib.sha256(json.dumps(data,sort_keys=True,allow_nan=False).encode()).hexdigest()


def validate(profile,hw):
    keys={'source','schema','hardware','distance_scale','samples','sha256','method'}
    if not isinstance(profile,dict) or set(profile)!=keys or profile['schema']!=3 or profile['method']!='visual':
        raise ValueError('Unknown saved calibration format')
    if profile['hardware']!=fingerprint(hw):
        raise ValueError('Hardware configuration changed. Run a new trial.')
    if profile['sha256']!=digest({k:v for k,v in profile.items() if k!='sha256'}):
        raise ValueError('Damaged trial record')
    def ok(v,low,high):
        return type(v) in (int,float) and math.isfinite(v) and low<=v<=high
    if not (ok(profile['distance_scale'],.955,1.045)
            and isinstance(profile['source'],str) and profile['source']
            and type(profile['samples']) is int and profile['samples']>=2):
        raise ValueError('Invalid trial record')
    return profile


def learn(nav,source):
    calibration=nav.straight_fix
    if nav.state!='done' or not calibration:
        raise ValueError('No accepted calibration. Previous record retained.')
    values=nav.scale_samples
    if len(values)<2:
        raise ValueError('Too few measured straights. Previous record retained.')
    distance=median(values)
    if not calibration.get('verified') or calibration.get('method')!='visual':
        raise ValueError('Missing independent visual start check')
    out=dict(source=source,schema=3,hardware=fingerprint(nav.h),method='visual',
             distance_scale=distance,samples=len(values))
    out['sha256']=digest(out)
    return validate(out,nav.h)


def save(path,profile,hw):
    validate(profile,hw)
    path=Path(path)
    path.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent,mode='w',encoding='utf8',delete=False) as f:
        json.dump(profile,f,indent=2)
        f.flush()
        os.fsync(f.fileno())
    os.replace(f.name,path)


def load(path,hw):
    try:
        return validate(json.loads(Path(path).read_text(encoding='utf8')),hw)
    except FileNotFoundError:
        raise ValueError('No trial record. Run python3 run.py --trial first.') from None
