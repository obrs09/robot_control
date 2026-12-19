"""Independent truth metrics; missing measurements never become zero error."""
import math
import numpy as np


def stats(values):
    a = np.asarray([v for v in values if v is not None and math.isfinite(v)], dtype=float)
    if not len(a):
        return {'count': 0, 'mean': None, 'rms': None, 'p95': None, 'max': None, 'min': None}
    return {'count': len(a), 'mean': float(a.mean()), 'rms': float(np.sqrt(np.mean(a*a))),
            'p95': float(np.percentile(a, 95)), 'max': float(a.max()), 'min': float(a.min())}


def box_gap(x, y, obstacles, robot_radius=.34):
    gaps = [math.hypot(max(abs(x-o['x'])-o['sx']/2, 0.),
                       max(abs(y-o['y'])-o['sy']/2, 0.))-robot_radius for o in obstacles]
    return min(gaps) if gaps else None


def summarize(samples, resources, case, events):
    active = [s for s in samples if s['phase'] in ('navigation', 'injected')]
    arc = [s for s in active if s['arc_started']]
    positions = [s for s in active if s['x'] is not None]
    distance = sum(math.hypot(b['x']-a['x'], b['y']-a['y']) for a,b in zip(positions, positions[1:]))
    wall = active[-1]['wall']-active[0]['wall'] if len(active)>1 else 0.
    sim = active[-1]['sim']-active[0]['sim'] if len(active)>1 else 0.
    finite_angle = positions[-1]['front_deg']-positions[0]['front_deg'] if positions else None
    result = {'samples': len(active), 'beam': stats(s['beam_deg'] for s in active),
        'beam_coverage': sum(s['beam_deg'] is not None for s in active)/max(1,len(active)),
        'target_visible_ratio': sum(s['target_visible'] for s in active)/max(1,len(active)),
        'path_length_m': distance, 'wall_sec': wall, 'sim_sec': sim,
        'real_time_factor': sim/wall if wall else None,
        'arc_radius_deviation_m': stats(abs(s['radius_m']-case['radius']) for s in arc if s['radius_m'] is not None),
        'max_arc_radius_m': max((s['radius_m'] for s in arc if s['radius_m'] is not None), default=None),
        'min_clearance_m': min((s['gap_m'] for s in active if s['gap_m'] is not None), default=None),
        'max_abs_front_deg': max((abs(s['front_deg']) for s in active if s['front_deg'] is not None), default=None),
        'swept_angle_deg': finite_angle,
        'endpoint_radius_error_m': abs(positions[-1]['radius_m']-case['radius']) if positions else None,
        'plans': sum(e['type']=='path' for e in events),
        'cpu_core_percent': stats(r['cpu_core_percent'] for r in resources[1:]),
        'rss_mib': stats(r['rss_mib'] for r in resources),
        'viewer_process_seen': any(r['viewer_pids'] for r in resources)}
    if len(active)>1:
        result['scan_hz_sim'] = (active[-1]['scan_count']-active[0]['scan_count'])/max(sim, .001)
        result['camera_hz_sim'] = (active[-1]['image_count']-active[0]['image_count'])/max(sim, .001)
    return result
