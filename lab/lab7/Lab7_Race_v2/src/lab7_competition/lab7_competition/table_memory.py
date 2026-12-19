"""Persistent table extrinsics. Mobile navigation never reads this file."""
from collections import deque
from datetime import datetime, timezone
from hashlib import sha256
import json
from pathlib import Path
import time

import numpy as np

from lab6_vision.files import SIDES, stereo_files
from lab6_vision.geometry import transform_to_matrix
from .lab5_math import inverse, matrix_from_pose
from .station_tags import station_tag_parameters


def binding(name, st, files, config, hardware_dir):
    """Bind left/right to this PC, devices, intrinsics and physical table reference."""
    tags = stereo_files(st, 'tag_params', config, relative_to=hardware_dir)
    machine = Path('/etc/machine-id')
    data = {'station': name, 'machine': sha256(machine.read_bytes()).hexdigest() if machine.exists() else None,
            'base_from_tag': [*st['base_from_tag_xyz_m'], *st['base_from_tag_quat_xyzw']],
            'tag_id': int(st['tag_id']), 'tag_size_m': st['tag_size_m'], 'image_size': [1280, 720]}
    for side in SIDES:
        params = station_tag_parameters(tags[side], name, side, data['tag_id'], st['tag_size_m'])
        device = Path(st[side + '_device'])
        links = sorted(p.name for p in Path('/dev/v4l/by-id').glob('*') if p.resolve() == device.resolve())
        data[side] = {'device': str(device), 'usb': links, 'family': params['family'],
                      'size': params['tag.sizes'][0], 'intrinsics': sha256(files[side].read_bytes()).hexdigest()}
    if data['left']['size'] != data['right']['size'] or data['left']['family'] != data['right']['family']:
        raise ValueError(f'{name}: left and right must identify the same table tag')
    return data


def rigid(H):
    H = np.asarray(H, dtype=float)
    if (H.shape != (4, 4) or not np.isfinite(H).all() or not np.allclose(H[3], [0, 0, 0, 1])
            or not np.allclose(H[:3, :3].T @ H[:3, :3], np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(H[:3, :3]), 1.)):
        raise ValueError('Invalid rigid transform')
    return H


def validate_pair(pair, ref):
    tag = matrix_from_pose(ref['base_from_tag'])
    H = [rigid(h) for h in pair]
    if len(H) != 2 or any((h @ tag)[2, 3] <= 0 for h in H):
        raise ValueError('Expected two cameras facing the table tag')
    if np.linalg.norm(inverse(H[0])[:3, 3] - inverse(H[1])[:3, 3]) < .005:
        raise ValueError('Indistinguishable stereo camera centres')
    return H


def saved_pair(name, st, files, config, hardware_dir):
    mode = st.get('table_tag_mode', 'auto')
    if mode not in ('live', 'auto', 'saved'):
        raise ValueError(f'{name}: table_tag_mode must be live, auto or saved')
    if mode == 'live':
        return None
    path = hardware_dir / 'calibration' / 'table_tags.json'
    try:
        records = json.loads(path.read_bytes()) if path.exists() else {}
        if not isinstance(records, dict):
            raise ValueError('Invalid table tag file')
        if name not in records and mode == 'auto':
            return None
        if name not in records:
            raise ValueError('Missing saved table calibration')
        record = records[name]
        ref = binding(name, st, files, config, hardware_dir)
        if record['version'] != 1 or record['binding'] != ref:
            raise ValueError('Camera or tag settings changed')
        return validate_pair([record['camera_from_base'][s] for s in SIDES], ref)
    except (KeyError, TypeError, ValueError, OSError) as exc:
        raise ValueError(f'{name}: {exc}. Check setup and run --record-tags {name}') from exc


class StablePair:
    """Require fresh, distinct observations from both cameras before saving."""
    def __init__(self, ref, start_ns):
        self.ref = ref
        self.start_ns = start_ns
        self.last = [start_ns, start_ns]
        self.window = deque(maxlen=8)
        self.reason = 'waiting for both table tags'

    def push(self, stamps, transforms, now_ns):
        if (any(t <= prev or not -50_000_000 <= now_ns-t <= 500_000_000
                for t, prev in zip(stamps, self.last)) or abs(stamps[0]-stamps[1]) > 100_000_000):
            return None
        pair = [rigid(h) for h in transforms]
        if any(h[2, 3] <= 0 for h in pair):
            raise ValueError('Table tag is behind a camera')
        self.last = list(stamps)
        self.window.append((min(stamps), pair))
        if len(self.window) < self.window.maxlen or now_ns-self.window[0][0] > 2_000_000_000:
            self.reason = 'waiting for 8 fresh left/right observations in 2 seconds'
            return None
        means = []
        for batch in np.array([p for _, p in self.window]).transpose(1, 0, 2, 3):
            H = np.eye(4)
            H[:3, 3] = np.median(batch[:, :3, 3], axis=0)
            u, _, vt = np.linalg.svd(batch[:, :3, :3].mean(axis=0))
            H[:3, :3] = u @ vt
            err = np.linalg.norm(batch[:, :3, 3] - H[:3, 3], axis=1)
            cos = (np.einsum('nij,ij->n', batch[:, :3, :3], H[:3, :3]) - 1.) / 2.
            if max(err) > .005 or min(cos) < np.cos(np.deg2rad(1.5)):
                self.reason = 'unstable table tag pose (5 mm / 1.5 deg limits)'
                return None
            means.append(H)
        inv_tag = inverse(matrix_from_pose(self.ref['base_from_tag']))
        pair = validate_pair([h @ inv_tag for h in means], self.ref)
        return {'version': 1, 'binding': self.ref, 'samples': len(self.window),
                'recorded_utc': datetime.now(timezone.utc).isoformat(),
                'camera_from_base': {s: h.tolist() for s, h in zip(SIDES, pair)}}


def collect(node, name, ref, child, timeout=60):
    import rclpy
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener

    buf = Buffer()
    listener = TransformListener(buf, node)
    clock = node.get_clock()
    samples = StablePair(ref, clock.now().nanoseconds)
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if child.poll() is not None:
            raise RuntimeError('Camera launch exited')
        rclpy.spin_once(node, timeout_sec=.05)
        try:
            poses = [buf.lookup_transform(f'{name}_camera_{s}', f'{name}_tag_{s}', Time()) for s in SIDES]
        except TransformException:
            continue
        stamps = [p.header.stamp.sec * 10**9 + p.header.stamp.nanosec for p in poses]
        record = samples.push(stamps, [transform_to_matrix(p) for p in poses], clock.now().nanoseconds)
        if record:
            return record
    raise TimeoutError(f'{name}: {samples.reason}. Check both views of tag {ref["tag_id"]}.')

