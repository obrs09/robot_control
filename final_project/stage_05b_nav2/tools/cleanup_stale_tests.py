"""Remove only orphaned processes from this stage's isolated acceptance runs."""
from pathlib import Path
import os
import signal
import time

stale = []
for proc in Path('/proc').glob('[0-9]*'):
    try:
        env = dict(item.split(b'=', 1) for item in (proc/'environ').read_bytes().split(b'\0') if b'=' in item)
        partition = env.get(b'IGN_PARTITION', b'').decode()
        if not partition.startswith('lighting_stage5b_test_'):
            continue
        owner = partition.removeprefix('lighting_stage5b_test_')
        if not owner.isdigit():
            continue
        driver = Path('/proc')/owner/'cmdline'
        if driver.exists() and b'/stage_05b_nav2/tests/acceptance.py' in driver.read_bytes():
            continue
        pid = int(proc.name)
        stale.append((pid, (proc/'cmdline').read_bytes()))
        os.kill(pid, signal.SIGINT)
    except (OSError, ValueError):
        pass
print('Stale acceptance processes sent SIGINT:', [pid for pid, _ in stale], flush=True)
time.sleep(2)
for pid, identity in stale:
    try:
        os.kill(pid, signal.SIGTERM)
    except ProcessLookupError:
        pass
time.sleep(2)
for pid, identity in stale:
    try:
        if Path(f'/proc/{pid}/cmdline').read_bytes() == identity:
            os.kill(pid, signal.SIGKILL)
    except OSError:
        pass
