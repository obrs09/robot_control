"""Build typed ROS parameter files for mobile and workstation AprilTags."""
import atexit
import math
from pathlib import Path
import tempfile

import yaml


def detector_file(params):
    """Pass a real YAML sequence directly to rcl, including for a single numeric TF name."""
    tags = params.get('tag', params)
    frames = tags.get('frames', tags.get('tag.frames'))
    ids = tags.get('ids', tags.get('tag.ids'))
    sizes = tags.get('sizes', tags.get('tag.sizes'))
    if not isinstance(frames, list) or not frames or not all(isinstance(s, str) and s for s in frames):
        raise ValueError('tag.frames must be a non-empty array of strings')
    if len(frames) != len(ids) or len(frames) != len(sizes):
        raise ValueError('tag.ids, tag.frames and tag.sizes must have the same length')
    # The temporary file is supplied to exactly one node, including namespaced cameras.
    with tempfile.NamedTemporaryFile('w', encoding='utf-8', prefix='lab7_tags_', suffix='.yaml',
                                     delete=False) as f:
        atexit.register(Path(f.name).unlink, missing_ok=True)
        yaml.safe_dump({'/**': {'ros__parameters': params}}, f, sort_keys=False, default_flow_style=None)
    return f.name


def mobile_tag_parameters(template, mobile):
    with open(template, encoding='utf-8') as stream:
        params = yaml.safe_load(stream)['apriltag']['ros__parameters']
    if mobile.get('straight_test'):
        # Preserve narrow edges on the oblique wall marker. Limit work to two CPU threads.
        params['detector'].update(decimate=1.0,threads=2)
    frames = [str(tag) for tag in mobile.get('tag_world_poses', {})]
    if frames:
        aliases = {str(k): v for k, v in mobile.get('tag_ids', {}).items()}
        labels = [str(aliases.get(frame, frame)) for frame in frames]
        if not all(label.isdecimal() for label in labels):
            raise ValueError('For a nonnumeric tag TF name, give its printed ID in mobile.tag_ids')
        ids = list(map(int, labels))
        if len(set(ids)) != len(ids):
            raise ValueError('Tag frames need distinct nonnegative printed IDs in mobile.tag_ids')
        size = float(mobile.get('tag_size_m', params['size']))
        params['size'] = size
        params['tag'] = {'ids': ids, 'frames': frames, 'sizes': [size] * len(ids)}
    return params


def _node_sections(tree, prefix=''):
    for key, value in tree.items():
        if not isinstance(value, dict):
            continue
        path = '/'.join(part.strip('/') for part in (prefix, str(key)) if part)
        if 'ros__parameters' in value:
            yield path, value['ros__parameters']
        else:
            yield from _node_sections(value, path)


def _flatten(tree, prefix=''):
    for key, value in tree.items():
        name = prefix + key
        if isinstance(value, dict):
            yield from _flatten(value, name + '.')
        else:
            yield name, value


def station_tag_parameters(file, station, side, tag_id, default_size):
    """Keep detector tuning and measured size; publish one TF for the table tag."""
    params = {'family': '36h11', 'size': float(default_size),
              'pose_estimation_method': 'pnp', 'qos_profile': 'sensor_data'}
    if file is not None:
        with open(file, encoding='utf-8') as stream:
            tree = yaml.safe_load(stream)
        if not isinstance(tree, dict):
            raise ValueError(f'{file}: expected a ROS parameter file')
        sections = dict(_node_sections(tree))
        # The Lab 2 files are keyed by unnamespaced apriltag_left/apriltag_right.
        choices = ['**', 'apriltag', f'apriltag_{side}', f'{side}_apriltag',
                   f'lab7/{station}/apriltag_{side}', f'lab7/{station}/{side}_apriltag']
        matches = [sections[name] for name in choices if name in sections]
        if not matches:
            raise ValueError(f'{file}: missing ros__parameters for apriltag_{side} at station {station}')
        for values in matches:
            params.update(_flatten(values))
    ids = params.get('tag.ids', [])
    sizes = params.get('tag.sizes', [])
    if ids and tag_id not in ids:
        raise ValueError(f'{file}: table tag {tag_id} is absent from tag.ids {ids}')
    if sizes and len(sizes) != len(ids):
        raise ValueError(f'{file}: tag.sizes and tag.ids must have the same length')
    size = float(sizes[ids.index(tag_id)] if sizes else params['size'])
    if not math.isfinite(size) or size <= 0:
        raise ValueError(f'{file}: invalid physical size for table tag {tag_id}')
    params['tag.ids'] = [tag_id]
    params['tag.sizes'] = [size]
    params['tag.frames'] = [f'{station}_tag_{side}']
    return params
