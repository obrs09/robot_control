"""Capture stacks of the test-owned simulator after a diagnostic failure."""
import os
from pathlib import Path
import subprocess
import time

root = Path(__file__).resolve().parents[1]
log = root/'artifacts/acceptance.log'
deadline = time.monotonic()+300
while time.monotonic() < deadline:
    if log.exists() and 'Keeping failed test live' in log.read_text():
        for proc in Path('/proc').glob('[0-9]*'):
            try:
                command = (proc/'cmdline').read_bytes()
                if b'ign gazebo -s' not in command:
                    continue
                env = dict(x.split(b'=', 1) for x in (proc/'environ').read_bytes().split(b'\0') if b'=' in x)
                partition = env.get(b'IGN_PARTITION', b'').decode()
                if not partition.startswith('lighting_stage5b_test_'):
                    continue
                owner = partition.removeprefix('lighting_stage5b_test_')
                if b'/stage_05b_nav2/tests/acceptance.py' not in Path(f'/proc/{owner}/cmdline').read_bytes():
                    continue
                path = root/'artifacts/headless/gazebo_stack.log'
                with path.open('w') as stream:
                    subprocess.run(['gdb', '-batch', '-p', proc.name, '-ex', 'set pagination off',
                        '-ex', 'thread apply all bt 14', '-ex', 'detach'], stdout=stream, stderr=subprocess.STDOUT, timeout=25)
                print('Captured test simulator PID', proc.name, flush=True)
                raise SystemExit(0)
            except OSError:
                continue
    time.sleep(.5)
print('No failure captured', flush=True)
