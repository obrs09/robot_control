"""Identity-checked process ownership and bounded cleanup, Linux only."""
import json
import os
from pathlib import Path
import signal
import time
import psutil


def atomic_json(path, value):
    path = Path(path)
    temporary = path.with_name(path.name+'.tmp')
    temporary.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False))
    temporary.replace(path)


def identity(pid):
    # WSL can adjust its wall-clock boot time between Python processes. Linux
    # start ticks and boot ID identify a process without that clock dependency.
    stat = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
    return {'pid': pid, 'start_ticks': int(stat[19]),
            'boot_id': Path('/proc/sys/kernel/random/boot_id').read_text().strip()}


def alive(ref):
    try:
        p = psutil.Process(ref['pid'])
        return identity(ref['pid']) == ref and p.status() != psutil.STATUS_ZOMBIE
    except (OSError, psutil.NoSuchProcess, psutil.AccessDenied, KeyError):
        return False


def signal_owned(ref, sig):
    if alive(ref):
        os.kill(ref['pid'], sig)


def tree_refs(pid):
    try:
        parent = psutil.Process(pid)
        return [identity(p.pid) for p in [parent, *parent.children(recursive=True)] if p.is_running()]
    except psutil.NoSuchProcess:
        return []


def cleanup(process, refs=None):
    refs = refs or tree_refs(process.pid)
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
    end = time.monotonic()+12
    while time.monotonic() < end and any(alive(r) for r in refs):
        time.sleep(.1)
    for sig in (signal.SIGTERM, signal.SIGKILL):
        for ref in reversed(refs):
            signal_owned(ref, sig)
        end = time.monotonic()+3
        while time.monotonic() < end and any(alive(r) for r in refs):
            time.sleep(.1)
    if process.poll() is None:
        process.wait(timeout=3)
    return [ref for ref in refs if alive(ref)]
