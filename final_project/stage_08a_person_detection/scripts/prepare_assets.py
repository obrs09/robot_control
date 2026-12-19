"""Fetch the pinned, public experiment assets. Verify immutable Git blobs before use."""
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
from urllib.request import Request, urlopen

STAGE = Path(__file__).resolve().parents[1]
ASSETS = STAGE / 'assets'
REV = '8163eb4b5e7e21985c6591d1c0bfb56468c0093f'
REPO = 'osrf/gazebo_models'
MODEL_URL = 'https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_nano.onnx'


def fetch(url):
    with urlopen(Request(url, headers={'User-Agent': 'lighting-robot-8a'}), timeout=45) as r:
        return r.read()


def install(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        tmp.write(data)
    os.replace(tmp.name, path)


def git_blob(data):
    return hashlib.sha1(b'blob '+str(len(data)).encode()+b'\0'+data).hexdigest()


def main():
    tree = json.loads(fetch(f'https://api.github.com/repos/{REPO}/git/trees/{REV}?recursive=1'))['tree']
    def get_blob(item):
        name = item['path']
        dest = ASSETS/'gazebo'/name
        if dest.exists() and git_blob(dest.read_bytes()) == item['sha']:
            return
        data = fetch(f'https://raw.githubusercontent.com/{REPO}/{REV}/{name}')
        if git_blob(data) != item['sha']:
            raise ValueError(f'Unexpected content: {name}')
        install(dest, data)
    selected = [i for i in tree if i['type'] == 'blob' and
                (i['path'].startswith('person_standing/') or i['path'] == 'LICENSE')]
    if not any(i['path'].endswith('/standing.dae') for i in selected):
        raise RuntimeError('Model is missing from pinned revision')
    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(get_blob, selected))
    model = ASSETS/'weights/yolox_nano.onnx'
    data = model.read_bytes() if model.is_file() else fetch(MODEL_URL)
    checksum = hashlib.sha256(data).hexdigest()
    lock = STAGE/'config/weights.sha256'
    if lock.exists() and checksum != lock.read_text().strip():
        raise ValueError('YOLOX weight checksum mismatch')
    if not model.is_file():
        install(model, data)
    lic = ASSETS/'weights/LICENSE'
    if not lic.exists():
        install(lic, fetch('https://raw.githubusercontent.com/Megvii-BaseDetection/YOLOX/0.1.1rc0/LICENSE'))
    print(f'{len(selected)} verified Gazebo files; YOLOX-Nano {len(data)} bytes; SHA256 {checksum}', flush=True)


if __name__ == '__main__':
    main()
