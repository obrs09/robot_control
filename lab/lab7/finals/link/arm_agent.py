#!/usr/bin/env python3
"""Arm side of the finals link. Runs the UNCHANGED arm program and presses its Enter for you.

  python3 arm_agent.py [--done-delay 1.0] -- python3 .../stack_blocks.py --go --wait-ready

- The arm builds its tower and stops at "Tower done. Press Enter ...".
- When the mobile robot reports "arrived" (signal_station.py arrive, sent over ssh by mobile_agent.py)
  this agent presses Enter -> the arm drops the 4 blocks into the tube.
- After "phase 2 done" and a short pause (last block falling) it reports DONE -> the robot drives on.
- If the arm program ends without finishing, it reports FAILED: the robot then keeps waiting
  (press Enter in the ROBOT window to send it on).
- Pressing Enter in this window yourself still works (manual backup).
"""
import argparse
import os
import re
import socket
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import signal_station as sig  # noqa: E402
from ptyrun import PtyChild  # noqa: E402

PROMPT = 'Tower done. Press Enter'
FINISHED = re.compile(r'phase 2 done: (\d+) block')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--done-delay', type=float, default=1.0, help='seconds after the last drop before DONE')
    ap.add_argument('--keep-open', action='store_true', help='wait for Enter before closing at the end')
    ap.add_argument('--dir', default=None, help='message folder (testing only)')
    ap.add_argument('cmd', nargs=argparse.REMAINDER)
    a = ap.parse_args()
    sig.set_dir(a.dir)
    cmd = a.cmd[1:] if a.cmd[:1] == ['--'] else a.cmd
    if not cmd:
        ap.error('give the arm command after --')
    host = socket.gethostname().split('.')[0]

    sig.reset()
    sig.write(sig.PID, str(os.getpid()))
    sig.write(sig.STATE, 'building the tower')
    st = dict(prompt=False, arrived=False, sent=False, done_at=None, count=None, reported=False, tail=[])

    def say(msg):
        print('\n\033[1;36m[link %s] %s\033[0m' % (host, msg), flush=True)

    def press():
        st['sent'] = True
        sig.write(sig.STATE, 'dropping blocks into the tube')
        say('mobile robot is here -> pressing Enter: blocks go into the tube')
        child.send(b'\n')

    def on_partial(text):
        if PROMPT in text and not st['prompt']:
            st['prompt'] = True
            if st['arrived'] and not st['sent']:
                press()
            elif not st['sent']:
                sig.write(sig.STATE, 'tower done, waiting for the mobile robot')
                say('tower done - waiting for the mobile robot (or press Enter here yourself)')

    def on_line(line):
        st['tail'] = (st['tail'] + [line])[-6:]
        on_partial(line)
        m = FINISHED.search(line)
        if m and st['done_at'] is None:
            st['count'] = int(m.group(1))
            st['done_at'] = time.time() + a.done_delay

    def report_done():
        if not st['reported']:
            st['reported'] = True
            sig.write(sig.DONE, str(st['count']))
            sig.write(sig.STATE, 'done (%d blocks in the tube)' % st['count'])
            say('DONE: %d block(s) in the tube -> the mobile robot may drive on' % st['count'])

    def on_tick():
        if not st['arrived'] and os.path.exists(sig.ARRIVED):
            st['arrived'] = True
            say('message: mobile robot arrived at this station')
            if st['prompt'] and not st['sent']:
                press()
            elif not st['prompt']:
                say('tower not finished yet - the tube drops start as soon as it is')
        if st['done_at'] is not None and time.time() >= st['done_at']:
            report_done()

    def on_input(data):
        if st['prompt'] and not st['sent'] and data.strip() == b'':
            st['sent'] = True
            sig.write(sig.STATE, 'dropping blocks into the tube (Enter pressed by hand)')

    print('\033]0;%s arm (finals)\007' % host, end='', flush=True)
    say('arm program starting; it waits for the mobile robot after the tower')
    child = PtyChild(cmd, on_line=on_line, on_partial=on_partial, on_tick=on_tick, on_input=on_input)
    rc = child.run()
    if st['done_at'] is not None:
        time.sleep(max(0.0, st['done_at'] - time.time()))
        report_done()
    else:
        why = 'arm program ended (exit %s) before finishing the tube drops: %s' % (rc, ' | '.join(st['tail'][-3:]))
        sig.write(sig.FAILED, why)
        sig.write(sig.STATE, 'FAILED')
        say('FAILED - %s\n   The mobile robot will WAIT at this station: press Enter in the ROBOT window to send it on.' % why)
    try:
        os.remove(sig.PID)
    except OSError:
        pass
    if a.keep_open and sys.stdin.isatty():
        input('\n[%s] finished. Press Enter to close this window. ' % host)
    return 0


if __name__ == '__main__':
    sys.exit(main())
