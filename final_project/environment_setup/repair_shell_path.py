"""Repair the two confirmed CUDA PATH assignments in this WSL user's .bashrc.

Run with /usr/bin/python3 from a shell that does not source .bashrc.
Unrelated Conda, CUDA and ROS settings are preserved. A backup is made first.
"""

from datetime import datetime
from pathlib import Path
import shutil
import subprocess


def main():
    bashrc = Path.home() / '.bashrc'
    original = bashrc.read_text()
    slash = chr(92)
    replacements = {
        'export PATH=/usr/local/cuda-12.8/bin:' + slash:
            'export PATH="/usr/local/cuda-12.8/bin${PATH:+:${PATH}}"',
        'export LD_LIBRARY_PATH=/usr/local/cuda-12.8/lib64:' + slash:
            'export LD_LIBRARY_PATH="/usr/local/cuda-12.8/lib64${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"',
    }
    lines = original.splitlines(keepends=True)
    changed = 0
    for index, line in enumerate(lines):
        replacement = replacements.get(line.rstrip('\r\n'))
        if replacement is not None:
            lines[index] = replacement + '\n'
            changed += 1
    if changed == 0:
        print('No matching broken CUDA lines; no files changed.')
        return
    if changed != 2:
        raise RuntimeError('Expected exactly two broken lines; refusing an ambiguous edit.')
    repaired = ''.join(lines)
    subprocess.run(['/bin/bash', '-n'], input=repaired, text=True, check=True)
    backup = bashrc.with_name('.bashrc.before-path-fix-' + datetime.now().strftime('%Y%m%d-%H%M%S'))
    if backup.exists():
        raise RuntimeError('Backup already exists; refusing to overwrite it.')
    shutil.copy2(bashrc, backup)
    bashrc.write_text(repaired)
    print(f'Repaired {changed} lines in {bashrc}')
    print(f'Backup: {backup}')
    subprocess.run(['/usr/bin/diff', '-u', str(backup), str(bashrc)], check=False)


if __name__ == '__main__':
    main()
