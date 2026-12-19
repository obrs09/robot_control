"""Blind stacking geometry for four equal-height cubes on a level support."""
import numpy as np


def stack_layer(st, level):
    if not 1 <= level <= 4:
        raise ValueError('Stack level must be 1 through 4')
    x, y, support = st['stack_base_m']
    z = support + level * st['cube_height_m']
    return {'layer': level, 'top_m': [x,y,z],
            'pick_tcp_m': [x,y,z-st['press_m']],
            'release_tcp_m': [x,y,z+st['stack_release_gap_m']]}


def stack_item(station, st, level, source):
    return {**stack_layer(st,level), 'item_id': f'{station}-{level:02d}',
            'source_xyz_m': list(map(float, source))}


def stack_transfer_allowed(mode, pick, place, stack, st):
    def at(actual, expected):
        return np.allclose(actual, expected, atol=1e-6, rtol=0)
    if not np.isfinite(pick).all() or not np.isfinite(place).all():
        return False
    if mode == 'unstack':
        return bool(stack) and at(pick,stack[-1]['top_m']) and at(place,st['chute_tcp_m'])
    if mode != 'stage' or len(stack) >= 4:
        return False
    region = np.asarray(st['pick_region_m'])
    return (np.all(pick[:2]>=region[:2]) and np.all(pick[:2]<=region[2:])
            and np.linalg.norm(pick[:2]-np.asarray(st['stack_base_m'][:2])) > st['cube_height_m']/2
            and at(place,stack_layer(st,len(stack)+1)['release_tcp_m']))


def unstack_settings(st, item):
    return {**st, 'grasp_z_source':'fixed', 'grasp_tcp_z_m':item['pick_tcp_m'][2],
            'table_z_m':st['stack_base_m'][2]}
