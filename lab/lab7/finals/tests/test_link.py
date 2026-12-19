#!/usr/bin/env python3
"""Offline end-to-end test of the finals link (no robots): 3 fake arms + fake run.py on this PC.
A: robot arrives BEFORE the tower is done.  B: tower done before the robot.  C: arm FAILS -> robot waits
until Enter is pressed by hand in the robot window."""
import json, os, socket, subprocess, sys, tempfile, time
HERE = os.path.dirname(os.path.abspath(__file__)); LINK = os.path.join(os.path.dirname(HERE), 'link')
REAL = sys.argv[1]
tmp = tempfile.mkdtemp(prefix='finals_test_')
me = socket.gethostname().split('.')[0]
cfg = {'user': 'x', 'stations': {s: {'host': me, 'ip': '127.0.0.1', 'dir': os.path.join(tmp, s)} for s in 'ABC'}}
json.dump(cfg, open(os.path.join(tmp, 'finals.json'), 'w'))
mob = os.path.join(tmp, 'mobile'); os.makedirs(mob)
os.symlink(os.path.join(HERE, 'fake_run.py'), os.path.join(mob, 'run.py'))
arms = {'A': ['8', '2'], 'B': ['1', '2'], 'C': ['3', '1', 'fail']}
logs, procs = {}, {}
for s, a in arms.items():
    logs[s] = open(os.path.join(tmp, 'arm_%s.log' % s), 'w')
    procs[s] = subprocess.Popen([sys.executable, os.path.join(LINK, 'arm_agent.py'), '--done-delay', '1', '--dir',
                                 cfg['stations'][s]['dir'], '--', sys.executable, os.path.join(HERE, 'fake_arm.py')] + a,
                                stdin=subprocess.DEVNULL, stdout=logs[s], stderr=subprocess.STDOUT)
time.sleep(0.5)
env = dict(os.environ, REAL_MOBILE=REAL)
m = subprocess.Popen([sys.executable, os.path.join(LINK, 'mobile_agent.py'), '--config', os.path.join(tmp, 'finals.json'),
                      '--mobile-dir', mob], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env)
os.set_blocking(m.stdout.fileno(), False)
out, t0, pressed = b'', time.time(), False
while m.poll() is None and time.time() - t0 < 90:
    try:
        d = m.stdout.read() or b''
    except BlockingIOError:
        d = b''
    out += d
    if b'ARM FAILED' in out and not pressed:
        time.sleep(1.0); m.stdin.write(b'\n'); m.stdin.flush(); pressed = True     # operator presses Enter
    time.sleep(0.1)
try:
    out += m.stdout.read() or b''
except BlockingIOError:
    pass
for p in procs.values():
    p.wait(timeout=20)
txt = out.decode('utf8', 'replace')
print(txt)
for s in 'ABC':
    print('---- arm %s ----' % s); print(open(os.path.join(tmp, 'arm_%s.log' % s)).read()[-900:])
ok = [l for l in txt.splitlines() if 'ROBOT LEFT' in l or 'FINISHED' in l]
print('==== RESULT:', ok, 'exit', m.returncode)
