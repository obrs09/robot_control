#!/usr/bin/env python3
"""Stand-in for stack_blocks.py (offline test): tower, the same Enter prompt, tube drops, same last line."""
import sys, time
tower_s, drop_s, fail = float(sys.argv[1]), float(sys.argv[2]), len(sys.argv) > 3 and sys.argv[3] == 'fail'
print('placing 4 blocks ...', flush=True)
time.sleep(tower_s)
if fail:
    print('!! could not reach block 3 - aborting', flush=True)
    sys.exit(1)
assert sys.stdin.isatty(), 'stdin must be a terminal'
k = input('\a\n   >>> [fake] Tower done. Press Enter to put the blocks into the tube (q = stop here) ')
for i in range(4, 0, -1):
    time.sleep(drop_s / 4)
    print('   block %d -> tube' % i, flush=True)
print('\nphase 2 done: 4 block(s) dropped into the tube. (arm stays where it is; --park-end to return)', flush=True)
