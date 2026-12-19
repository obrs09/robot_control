"""Interrupt only this stage's owned acceptance driver so its finally cleans up."""
from pathlib import Path
import os
import signal
matches = []
for path in Path('/proc').glob('[0-9]*'):
    try:
        args = (path/'cmdline').read_bytes().decode().split('\0')
        if any(a.endswith('/stage_05b_nav2/tests/acceptance.py') for a in args):
            matches.append(int(path.name))
    except (OSError, UnicodeError):
        pass
if len(matches) != 1:
    raise RuntimeError(f'Expected one owned acceptance test, got {matches}')
os.kill(matches[0], signal.SIGINT)
print('Interrupted test', matches[0])
