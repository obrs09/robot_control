"""Score the physical interval, preserving rejected depth estimates in the denominator."""
from collections import Counter
import hashlib
import json
import numpy as np
from lighting_person_variation.people import STAGE
from lighting_rgbd_refinement.config import PROFILE_FILE

FROZEN_PROFILE = '96d4ef5feb0f438a88b58357077f5aa8eb4459d4988b7c40f2d0270bd65c552f'
METRICS = ('distance_error_cm', 'position_cm', 'lamp_deg')
SETPOINT = 2.35


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def frozen_inputs():
    root = STAGE.parent
    inputs = [PROFILE_FILE, root / 'stage_08d_rgbd_refinement/lighting_rgbd_refinement/profiles.py',
              root / 'stage_08d_rgbd_refinement/lighting_rgbd_refinement/localizer.py',
              root / 'stage_08a_person_detection/assets/weights/yolox_nano.onnx',
              root / 'stage_08a_person_detection/config/experiment.yaml',
              root / 'stage_08b_person_rgbd/config/rgbd.yaml',
              root / 'stage_08b_person_rgbd/lighting_person_rgbd/depth.py',
              root / 'stage_08c_person_follow/config/follow.yaml',
              *[root / 'stage_08c_person_follow/lighting_person_follow' / (name + '.py')
                for name in ('control', 'follower', 'walk', 'fixture')]]
    if sha(PROFILE_FILE) != FROZEN_PROFILE:
        raise ValueError('The supplied profile differs from the published stage 8D calibration')
    return {str(p.relative_to(root)): sha(p) for p in inputs}


def read_rows(directory):
    return [json.loads(line) for line in (directory / 'frames.jsonl').read_text().splitlines()]


def statistics(values):
    if not len(values):
        return dict(n=0, mean=None, rms=None, p95=None, peak=None)
    v = np.array(values, dtype=float)
    if not np.isfinite(v).all():
        raise ValueError('Non-finite measurements')
    return dict(n=len(v), mean=float(np.mean(v)), rms=float(np.sqrt(np.mean(v**2))),
                p95=float(np.percentile(v, 95)), peak=float(np.max(v)))


def summarize(rows):
    valid = [r for r in rows if r['valid']]
    if not rows or any(r['setpoint_m'] != SETPOINT for r in rows):
        raise ValueError('Missing test interval or unexpected follow distance')
    signed = np.array([r['signed_distance_error_cm'] for r in rows])
    within = np.abs(signed) <= 5.
    # A rejected depth observation still has independent distance and lamp ground truth.
    return dict(frames=len(rows), valid_rgbd_frames=len(valid), detector_hits=sum(r['hit'] for r in rows),
                mean_distance_m=float(np.mean([r['distance_m'] for r in rows])),
                signed_bias_cm=float(signed.mean()), within_5cm_frames=int(within.sum()),
                within_5cm_percent=float(within.mean()*100), tracking_ready_frames=sum(r['control_valid'] for r in rows),
                invalid_reasons=dict(Counter(r['rgbd_reason'] for r in rows if not r['valid'])),
                errors={k:statistics([r[k] for r in (valid if k=='position_cm' else rows)]) for k in METRICS})
