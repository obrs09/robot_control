#!/usr/bin/env python3
"""Stand-in for the robot side of run.py (offline test). Uses the REAL wait_for_enter() from run.py."""
import importlib.util, os, sys, time
real = os.environ['REAL_MOBILE']
sys.path.insert(0, real)
spec = importlib.util.spec_from_file_location('realrun', os.path.join(real, 'run.py'))
mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
assert sys.stdin.isatty()
for st in 'ABC':
    print('driving to', st, flush=True); time.sleep(2)
    print('MOBILE_STATION %s-%d' % (st, 7), flush=True)
    t = time.time()
    if not mod.wait_for_enter(st):
        print('cancelled'); sys.exit(1)
    print('ROBOT LEFT %s after %.1f s' % (st, time.time() - t), flush=True)
print('driving to finish ... FINISHED', flush=True)
