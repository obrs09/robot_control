"""Publish a Wi-Fi selection policy as the SSH deployment account."""
import fcntl
import os
import stat
import subprocess
import sys
import tempfile
import time
from pathlib import Path


POLICY = Path("/var/lib/lighting-wifi/policy/selector")
ACK = Path("/run/lighting-wifi/accepted")


def version(path):
    info = path.lstat()
    if not stat.S_ISREG(info.st_mode):
        raise ValueError("Policy must be a regular file")
    return f"{info.st_ino}-{info.st_mtime_ns}"


def replace(path, data):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
        name = Path(tmp.name)
        try:
            tmp.write(data)
            tmp.flush()
            os.fchmod(tmp.fileno(), 0o644)
            os.fsync(tmp.fileno())
            os.replace(name, path)
            directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(directory)
            finally:
                os.close(directory)
        finally:
            name.unlink(missing_ok=True)


def acknowledged_version():
    try:
        return ACK.read_text()
    except FileNotFoundError:
        return None


def accepted(revision, timeout=50):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if acknowledged_version() == revision:
            return True
        time.sleep(.15)
    return False


def publish(data, initialize=False):
    if os.geteuid() == 0:
        raise ValueError("Run the updater as the SSH account")
    if not data or len(data) > 65536 or b"\0" in data:
        raise ValueError("Expected a shell policy of at most 64 KiB")
    subprocess.run(["/bin/sh", "-n"], input=data, check=True, timeout=3)
    with (POLICY.parent/".publish.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if POLICY.is_symlink():
            raise ValueError("Refusing a symbolic link as policy")
        if initialize and POLICY.exists():
            return version(POLICY)
        previous = POLICY.with_name("previous")
        # A publisher may have stopped after replacing the policy but before
        # confirmation. Preserve the last accepted rollback in that case.
        if POLICY.exists() and (not previous.exists() or acknowledged_version() == version(POLICY)):
            replace(previous, POLICY.read_bytes())
        replace(POLICY, data)
        revision = version(POLICY)
        if initialize or accepted(revision):
            return revision
        if version(POLICY) == revision and previous.is_file():
            replace(POLICY, previous.read_bytes())
            if not accepted(version(POLICY)):
                raise RuntimeError("Previous policy restored on disk; service confirmation is pending")
        raise RuntimeError("Service did not accept the new policy; check lighting-wifi.service")


if __name__ == "__main__":
    source = sys.argv[1:] or [str(Path(__file__).with_name("lighting-wifi"))]
    if len(source) != 1:
        raise SystemExit("Usage: update-selector.py [file|-]")
    data = sys.stdin.buffer.read(65537) if source[0] in ("-", "--initialize") else Path(source[0]).read_bytes()
    print(publish(data, initialize=source[0] == "--initialize"))
