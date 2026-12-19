"""Run a program inside its own pseudo-terminal, show its output here, and type into it.

Both the arm program (input()) and the mobile program (run.py: needs a real terminal and reads Enter
from it) are run unchanged. Typing in this window still reaches the program (manual backup), and
Ctrl+C here is passed on to the program, so its own safe-stop code runs.
"""
import fcntl
import os
import pty
import re
import select
import signal
import struct
import subprocess
import sys
import termios
import time

ANSI = re.compile(rb'\x1b\[[0-9;?]*[A-Za-z]|\x1b\][^\x07]*\x07')


class PtyChild:
    def __init__(self, argv, cwd=None, env=None, on_line=None, on_partial=None, on_tick=None, on_input=None):
        self.on_line = on_line or (lambda s: None)
        self.on_partial = on_partial or (lambda s: None)
        self.on_tick = on_tick or (lambda: None)
        self.on_input = on_input or (lambda b: None)
        self.master, slave = pty.openpty()
        attrs = termios.tcgetattr(slave)
        attrs[3] &= ~termios.ECHO               # do not echo what we type for the program (no double lines)
        termios.tcsetattr(slave, termios.TCSANOW, attrs)
        try:
            if sys.stdout.isatty():
                size = fcntl.ioctl(sys.stdout.fileno(), termios.TIOCGWINSZ, b'\0' * 8)
                fcntl.ioctl(slave, termios.TIOCSWINSZ, size)
        except OSError:
            pass
        self.proc = subprocess.Popen(argv, cwd=cwd, env=env, stdin=slave, stdout=slave, stderr=slave,
                                     start_new_session=True, close_fds=True)
        os.close(slave)
        self.buf = b''
        self.stdin_ok = True
        self.last_int = 0.0

    def send(self, data):
        """Type into the program (e.g. b'\\n' = Enter)."""
        try:
            os.write(self.master, data)
            return True
        except OSError:
            return False

    def interrupt(self):
        """Ctrl+C for the program (its own stop code runs); twice within 3 s = SIGTERM."""
        now = time.time()
        sig = signal.SIGTERM if now - self.last_int < 3.0 else signal.SIGINT
        self.last_int = now
        try:
            os.killpg(self.proc.pid, sig)
        except OSError:
            pass
        print('\n[link] Ctrl+C passed on to the program (%s)' % ('SIGTERM' if sig == signal.SIGTERM else 'SIGINT'),
              flush=True)

    def _text(self, data):
        self.buf += data
        while True:
            m = re.search(rb'\r?\n|\r(?!\n)', self.buf)
            if not m:
                break
            line, self.buf = self.buf[:m.start()], self.buf[m.end():]
            self.on_line(ANSI.sub(b'', line).decode('utf8', 'replace'))
        if self.buf:
            self.on_partial(ANSI.sub(b'', self.buf).decode('utf8', 'replace'))

    def run(self):
        """Relay until the program ends. Returns its exit code."""
        out = sys.stdout.buffer
        while True:
            fds = [self.master] + ([sys.stdin] if self.stdin_ok else [])
            try:
                r, _, _ = select.select(fds, [], [], 0.2)
            except KeyboardInterrupt:
                self.interrupt()
                continue
            except InterruptedError:
                continue
            try:
                if self.master in r:
                    try:
                        data = os.read(self.master, 65536)
                    except OSError:
                        data = b''
                    if not data:
                        break
                    out.write(data)
                    out.flush()
                    self._text(data)
                if self.stdin_ok and sys.stdin in r:
                    data = os.read(sys.stdin.fileno(), 4096)
                    if not data:
                        self.stdin_ok = False          # no keyboard (e.g. started in the background)
                    else:
                        self.on_input(data)
                        self.send(data)
                self.on_tick()
            except KeyboardInterrupt:
                self.interrupt()
        if self.buf:
            self.on_line(ANSI.sub(b'', self.buf).decode('utf8', 'replace'))
            self.buf = b''
        while True:
            try:
                return self.proc.wait()
            except KeyboardInterrupt:
                self.interrupt()
