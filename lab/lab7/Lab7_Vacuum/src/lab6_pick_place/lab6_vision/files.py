"""Resolve the Lab 2 desktop files or the packaged Lab 6 stereo calibration."""
from pathlib import Path


SIDES = ('left', 'right')


def stereo_files(settings, kind, packaged_dir, *, relative_to=None, desktop=None, tag_fallback=None):
    """Resolve left/right as a pair. Explicit paths are never silently replaced."""
    desktop = Path.home() / 'Desktop' if desktop is None else Path(desktop)
    packaged_dir = Path(packaged_dir)
    if kind == 'yaml':
        lab2 = [desktop / 'calibration' / side / (side + '.yaml') for side in SIDES]
        packaged = [packaged_dir / ('ost_' + side + '.yaml') for side in SIDES]
    elif kind == 'tag_params':
        lab2 = [desktop / ('apriltag_' + side + '_params.yaml') for side in SIDES]
        packaged = [tag_fallback, tag_fallback]
    else:
        raise ValueError(f'Unknown stereo file type {kind}')

    keys = [f'{side}_{kind}' for side in SIDES]
    values = [settings.get(key, 'auto') for key in keys]
    if values == ['auto', 'auto'] and lab2[0].is_file() != lab2[1].is_file():
        missing = next(path for path in lab2 if not path.is_file())
        raise FileNotFoundError(f'Incomplete Lab 2 pair, missing {missing}. Set {keys[0]} and {keys[1]} explicitly.')

    result = {}
    for side, key, value, preferred, fallback in zip(SIDES, keys, values, lab2, packaged):
        if value == 'course' and kind == 'tag_params' and tag_fallback is None:
            result[side] = None
            continue
        if value == 'auto':
            path = preferred if preferred.is_file() else fallback
            if path is None:
                result[side] = None  # Lab 7 supplies per-station AprilTag settings.
                continue
        else:
            if not isinstance(value, str) or not value.strip():
                raise ValueError(f'{key} must be a file path or auto')
            path = Path(value).expanduser()
            if not path.is_absolute():
                local = (Path.cwd() if relative_to is None else Path(relative_to)) / path
                path = local if local.is_file() else packaged_dir / path
        path = Path(path).resolve()
        if not path.is_file():
            raise FileNotFoundError(f'{key}: missing {path}')
        result[side] = path
    return result
