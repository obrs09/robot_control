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
    region = np.asarray(st['pick_region_m'])
    on_table = (np.all(pick[:2]>=region[:2]) and np.all(pick[:2]<=region[2:])
                and np.linalg.norm(pick[:2]-np.asarray(st['stack_base_m'][:2])) > st['cube_height_m']/2)
    if mode == 'table':
        return bool(st.get('stage_until_docked') and on_table and at(place,st['chute_tcp_m']))
    return mode == 'stage' and len(stack) < 4 and on_table and at(place,stack_layer(st,len(stack)+1)['release_tcp_m'])


def diversion_tail(steps):
    """Start the alternate destination at travel height, keeping suction engaged."""
    first = next(i for i, step in enumerate(steps) if step.name == 'transfer_above_place')
    return steps[first:]


def can_divert(next_step):
    # Both boundaries have the tool at travel height. Finish the layer once descent has started.
    return next_step in ('transfer_above_place', 'near_place')


def unstack_settings(st, item):
    settings = {**st, 'grasp_z_source':'fixed', 'grasp_tcp_z_m':item['pick_tcp_m'][2],
                'table_z_m':st['stack_base_m'][2]}
    if not st.get('park_between_drops', True) and item['layer'] > 1:
        # The normal retreat still lifts the empty cup vertically to travel height.
        # The next pick uses stack memory. Park at the observation pose after the last drop.
        settings['observation_tcp_m'] = []
    return settings
