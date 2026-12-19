#!/usr/bin/env python3
"""Mobile-robot side of the finals link. Runs the UNCHANGED maze program (run.py) and answers its
station Enter for you.

  python3 mobile_agent.py                    run.py --survey; stations A/B/C talk to the arms in finals.json
  python3 mobile_agent.py --from B           extra options are passed to run.py (here: start at station B)
  python3 mobile_agent.py --simulate-robot   NO robot: pretend to dock at A, B, C (tests the arms + messages)
  python3 mobile_agent.py --fake-arms 5      robot drives, but each station is released after 5 s (no arms)

At ">>> Station X stopped" the arm of station X gets "arrived" (over ssh); when it answers DONE this agent
presses Enter for run.py and the robot drives to the next station. If the arm FAILED or cannot be reached,
the robot keeps waiting: press Enter in this window to send it on. Ctrl+C stops the robot safely
(it is passed on to run.py).
"""
import argparse
import json
import os
import re
import socket
import subprocess
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
FINALS = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from ptyrun import PtyChild  # noqa: E402

STOPPED = re.compile(r'>>> Station ([ABC]) stopped')
SIGNAL = os.path.join(HERE, 'signal_station.py')


def say(msg, color='1;33'):
    print('\n\033[%sm[link robot] %s\033[0m' % (color, msg), flush=True)


class Arms:
    def __init__(self, cfg):
        self.cfg = cfg
        self.me = socket.gethostname().split('.')[0]

    def call(self, station, *args, timeout=40):
        s = self.cfg['stations'][station]
        if s.get('dir'):                       # testing: several stations on this PC
            args = list(args) + ['--dir', s['dir']]
        if s['host'] == self.me:
            cmd = [sys.executable, SIGNAL] + list(args)
        else:
            cmd = ['ssh', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8', '-o', 'ServerAliveInterval=3',
                   '%s@%s' % (self.cfg['user'], s['ip']), 'python3 %s %s' % (SIGNAL, ' '.join(args))]
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
            out = (r.stdout.strip().splitlines() or [''])[-1]
            return out if r.returncode == 0 else 'ERROR %s' % (r.stderr.strip()[-200:] or r.returncode)
        except (subprocess.TimeoutExpired, OSError) as e:
            return 'ERROR %s' % e


class Link:
    def __init__(self, cfg, fake_arms=None):
        self.cfg, self.fake_arms = cfg, fake_arms
        self.arms = Arms(cfg)
        self.waiting = None            # station the robot is waiting at
        self.lock = threading.Lock()
        self.release = None            # function that presses Enter for the robot

    def manual(self):
        with self.lock:
            if self.waiting:
                say('Enter pressed by hand -> robot leaves station %s' % self.waiting)
                self.waiting = None

    def docked(self, station):
        with self.lock:
            self.waiting = station
        threading.Thread(target=self._serve, args=(station,), daemon=True).start()

    def _go(self, station, why):
        with self.lock:
            if self.waiting != station:
                return False           # already released by hand
            self.waiting = None
        say('%s -> robot leaves station %s' % (why, station), '1;32')
        self.release()
        return True

    def _serve(self, station):
        if self.fake_arms is not None:
            say('station %s: fake arm, releasing in %.0f s' % (station, self.fake_arms))
            time.sleep(self.fake_arms)
            self._go(station, 'fake arm done')
            return
        s = self.cfg['stations'].get(station)
        if not s:
            say('station %s has no arm in finals.json - press Enter here to send the robot on' % station, '1;31')
            return
        name = '%s (%s)' % (station, s['host'])
        while True:                                   # 1) tell the arm
            if self.waiting != station:
                return
            r = self.arms.call(station, 'arrive')
            if r.startswith('OK'):
                say('station %s: arm told "robot arrived" (%s)' % (name, r[3:]))
                break
            say('station %s: could not reach the arm (%s) - retrying; Enter here sends the robot on' % (name, r),
                '1;31')
            time.sleep(2)
        last = None
        while True:                                   # 2) wait for DONE
            if self.waiting != station:
                return
            r = self.arms.call(station, 'wait-done', '-t', '20', timeout=45)
            if r.startswith('DONE'):
                self._go(station, 'station %s: arm DONE (%s block(s) in the tube)' % (name, r[5:]))
                return
            if r.startswith('FAILED'):
                say('station %s: ARM FAILED (%s)\n   The robot WAITS. Fix it, then press Enter here to send it on.'
                    % (name, r[7:]), '1;31')
                return
            if r != last:
                say('station %s: %s' % (name, r.replace('WAITING ', 'arm: ')))
                last = r
            if r.startswith('ERROR'):
                time.sleep(2)


def simulate(link, cfg):
    """No robot: dock at A, B, C in turn (to test the arms and the messages)."""
    ev = threading.Event()
    link.release = ev.set
    for st in ('A', 'B', 'C'):
        say('(simulated robot) driving to station %s ...' % st)
        time.sleep(2)
        print('>>> Station %s stopped. After loading, press ENTER to leave. Ctrl+C cancels.' % st, flush=True)
        ev.clear()
        link.docked(st)
        while not ev.is_set():
            r = [sys.stdin] if sys.stdin.isatty() else []
            import select
            if r and select.select(r, [], [], 0.2)[0]:
                sys.stdin.readline()
                link.manual()
                ev.set()
            else:
                ev.wait(0.2)
    say('(simulated robot) driving to the finish - done', '1;32')
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--config', default=os.path.join(HERE, 'finals.json'))
    ap.add_argument('--mobile-dir', default=os.path.join(FINALS, 'mobile'))
    ap.add_argument('--simulate-robot', action='store_true')
    ap.add_argument('--fake-arms', type=float, default=None, metavar='S')
    ap.add_argument('--keep-open', action='store_true')
    a, extra = ap.parse_known_args()
    cfg = json.load(open(a.config))
    link = Link(cfg, a.fake_arms)
    print('\033]0;mobile robot (finals)\007', end='', flush=True)
    say('stations: ' + '  '.join('%s=%s' % (k, v['host']) for k, v in sorted(cfg['stations'].items())))
    if a.simulate_robot:
        rc = simulate(link, cfg)
    else:
        args = extra or cfg.get('mobile_args', ['--survey'])
        cmd = [sys.executable, os.path.join(a.mobile_dir, 'run.py')] + args
        say('starting the maze program: ' + ' '.join(cmd[1:]))

        def on_line(line):
            m = STOPPED.search(line)
            if m:
                link.docked(m.group(1))

        def on_input(data):
            if data.strip() == b'':
                link.manual()

        child = PtyChild(cmd, cwd=a.mobile_dir, on_line=on_line, on_input=on_input)
        link.release = lambda: child.send(b'\n')
        rc = child.run()
        say('maze program ended (exit %s)' % rc, '1;32' if rc == 0 else '1;31')
    if a.keep_open and sys.stdin.isatty():
        input('\nPress Enter to close this window. ')
    return rc


if __name__ == '__main__':
    sys.exit(main())
