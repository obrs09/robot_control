#!/usr/bin/env python3
"""Messages between the mobile robot and ONE arm station. Runs on the arm PC (called over ssh).

  python3 signal_station.py arrive              robot is at this station -> arm may start the tube drops
  python3 signal_station.py wait-done [-t 25]   wait up to 25 s: prints DONE <n> / FAILED <why> / WAITING <state>
  python3 signal_station.py status              what the arm agent on this PC is doing
  python3 signal_station.py reset               forget old messages

The messages are small files in /tmp/finals_<user>/ on the arm PC (local to that PC).
"""
import argparse
import getpass
import os
import sys
import time

SIGDIR = ARRIVED = DONE = FAILED = STATE = PID = None


def set_dir(d=None):
    """Message folder (default /tmp/finals_<user>; tests run several stations on one PC with --dir)."""
    global SIGDIR, ARRIVED, DONE, FAILED, STATE, PID
    SIGDIR = d or os.path.join('/tmp', 'finals_%s' % getpass.getuser())
    ARRIVED, DONE, FAILED, STATE, PID = (os.path.join(SIGDIR, n) for n in ('arrived', 'done', 'failed', 'state', 'agent.pid'))


set_dir()


def write(path, text):
    os.makedirs(SIGDIR, exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        f.write(text)
    os.replace(tmp, path)


def read(path, default=''):
    try:
        with open(path) as f:
            return f.read().strip()
    except OSError:
        return default


def agent_running():
    try:
        pid = int(read(PID, '0'))
        if pid <= 0:
            return False
        os.kill(pid, 0)
        return True
    except (ValueError, OSError):
        return False


def state():
    if not agent_running():
        return 'arm agent not running'
    return read(STATE, 'unknown')


def reset():
    for p in (ARRIVED, DONE, FAILED):
        try:
            os.remove(p)
        except OSError:
            pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=('arrive', 'wait-done', 'status', 'reset'))
    ap.add_argument('-t', '--timeout', type=float, default=25.0)
    ap.add_argument('--dir', default=None, help='message folder (testing only)')
    a = ap.parse_args()
    set_dir(a.dir)
    if a.cmd == 'arrive':
        write(ARRIVED, '%.3f' % time.time())
        print('OK %s' % state(), flush=True)
    elif a.cmd == 'wait-done':
        t_end = time.time() + a.timeout
        while True:
            if os.path.exists(DONE):
                print('DONE %s' % read(DONE), flush=True)
                return 0
            if os.path.exists(FAILED):
                print('FAILED %s' % read(FAILED), flush=True)
                return 0
            if time.time() > t_end:
                print('WAITING %s' % state(), flush=True)
                return 0
            time.sleep(0.2)
    elif a.cmd == 'status':
        print('%s | arrived=%s done=%s failed=%s' % (state(), os.path.exists(ARRIVED), read(DONE, '-'),
                                                     read(FAILED, '-')))
    elif a.cmd == 'reset':
        reset()
        print('OK')
    return 0


if __name__ == '__main__':
    sys.exit(main())
