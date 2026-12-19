#!/usr/bin/python3 -I
"""Privilege boundary between the updatable selection policy and NetworkManager."""
import os
import pwd
import stat
import subprocess
import time
from pathlib import Path
from uuid import UUID


CONFIG = Path("/etc/lighting-console/wifi.conf")
POLICY = Path("/var/lib/lighting-wifi/policy/selector")
ACK = Path("/run/lighting-wifi/accepted")
ACCOUNT = "lighting-wifi"
NMCLI = "/usr/bin/nmcli"
WAIT, HOME, FIELD = 0, 10, 11


def profiles():
    values = dict(line.split("=", 1) for line in CONFIG.read_text().splitlines() if "=" in line)
    home, field = (str(UUID(values[key])) for key in ("HOME_UUID", "FIELD_UUID"))
    if home == field:
        raise ValueError("Home and field profiles must differ")
    return home, field


def nmcli(*args):
    return subprocess.check_output([NMCLI, *args], text=True, timeout=4).strip()


def connected():
    if not nmcli("-g", "GENERAL.STATE", "device", "show", "wlan0").startswith("100"):
        return None
    rows = nmcli("-t", "-f", "UUID,DEVICE", "connection", "show", "--active").splitlines()
    return next((r.split(":")[0] for r in rows if r.endswith(":wlan0")), None)


def version(path):
    info = path.lstat()
    if not stat.S_ISREG(info.st_mode):
        raise ValueError("Policy must be a regular file")
    return f"{info.st_ino}-{info.st_mtime_ns}"


class Selector:
    def __init__(self, account):
        if account.pw_uid == 0 or account.pw_gid == 0:
            raise ValueError("Policy requires an unprivileged account")
        self.uid, self.gid = account.pw_uid, account.pw_gid
        self.pair = self.accepted = None
        self.was_connected = False
        self.lost_at = time.monotonic()
        self.failed_home = False

    def decide(self, association, elapsed):
        # Only the child opens the operator-writable script, after dropping privileges.
        return subprocess.run(
            ["/bin/sh", str(POLICY), association, str(int(elapsed)), "failed" if self.failed_home else "pending"],
            user=self.uid, group=self.gid, extra_groups=(), cwd="/", umask=0o077,
            env={"PATH": "/usr/bin:/bin", "LC_ALL": "C"}, stdin=subprocess.DEVNULL,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2,
        ).returncode

    def step(self):
        pair, active = profiles(), connected()
        now = time.monotonic()
        if pair != self.pair or active in pair or self.was_connected:
            self.lost_at, self.failed_home, self.pair = now, False, pair
        self.was_connected = active in pair
        association = "home" if active == pair[0] else "field" if active == pair[1] else "away"
        revision = version(POLICY)
        action = self.decide(association, now - self.lost_at)
        if revision != version(POLICY):
            return .1
        if action not in (WAIT, HOME, FIELD):
            raise ValueError(f"Unrecognized selector decision {action}")
        if revision != self.accepted:
            tmp = ACK.with_suffix(".new")
            tmp.write_text(revision)
            tmp.chmod(0o644)
            tmp.replace(ACK)
            self.accepted = revision
        if active in pair:
            return 4
        if action == WAIT or (action == FIELD and not self.failed_home):
            return 2
        # Recheck after the unprivileged decision, including after any previous
        # blocking home attempt. Only identifiers from the root-owned config reach nmcli.
        if profiles() != pair or connected() in pair:
            return .1
        target, wait = (pair[0], 18) if action == HOME else (pair[1], 25)
        result = subprocess.run([NMCLI, "--wait", str(wait), "connection", "up", "uuid", target, "ifname", "wlan0"],
                                stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, timeout=wait+4)
        self.failed_home = action == HOME and result.returncode != 0
        if self.failed_home:
            return 1
        self.lost_at = time.monotonic()
        return 4 if result.returncode == 0 else 5


def main():
    os.environ["LC_ALL"] = "C"
    selector = Selector(pwd.getpwnam(ACCOUNT))
    last_error = None
    while True:
        try:
            delay = selector.step()
            last_error = None
        except (OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
            delay = 2
            if str(exc) != last_error:
                print(f"Wi-Fi selector: {exc}", flush=True)
                last_error = str(exc)
        time.sleep(delay)


if __name__ == "__main__":
    main()
