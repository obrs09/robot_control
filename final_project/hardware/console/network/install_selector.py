"""One-time administrator installation of the Wi-Fi policy runner."""
import fcntl
import grp
import os
import pwd
import shutil
import stat
import subprocess
import sys
import tempfile
import time
from datetime import datetime, timezone
from pathlib import Path


HERE = Path(__file__).resolve().parent
UNIT = "lighting-wifi.service"
ACCOUNT = "lighting-wifi"
STATE = Path("/var/lib/lighting-wifi")
ACCEPTED = Path("/run/lighting-wifi/accepted")


def run(*args):
    return subprocess.check_output(args, text=True, timeout=25).strip()


def association():
    config = dict(line.split("=", 1) for line in Path("/etc/lighting-console/wifi.conf").read_text().splitlines() if "=" in line)
    rows = run("nmcli", "-t", "-f", "UUID,DEVICE", "connection", "show", "--active").splitlines()
    current = [row.split(":")[0] for row in rows if row.endswith(":wlan0")]
    if len(current) != 1 or current[0] not in (config["HOME_UUID"], config["FIELD_UUID"]):
        raise RuntimeError("Connect to a configured Wi-Fi profile before installing")
    return current[0], run("nmcli", "-g", "GENERAL.CON-PATH", "device", "show", "wlan0")


def replace(destination, data, mode):
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=destination.parent, delete=False) as tmp:
        name = Path(tmp.name)
        try:
            tmp.write(data)
            tmp.flush()
            os.fchmod(tmp.fileno(), mode)
            os.fsync(tmp.fileno())
            os.replace(name, destination)
        finally:
            name.unlink(missing_ok=True)


def install_service(operator):
    if os.geteuid() != 0 or not operator:
        raise ValueError("Run once using sudo from the SSH deployment account")
    STATE.mkdir(mode=0o755, exist_ok=True)
    attrs = STATE.lstat()
    if not stat.S_ISDIR(attrs.st_mode) or attrs.st_uid != 0 or attrs.st_mode & 0o022:
        raise ValueError("The service state directory must be managed by root")
    os.chmod(STATE, 0o755)
    with (STATE/".install.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        install_locked(operator)


def install_locked(operator):
    owner = pwd.getpwnam(operator)
    if owner.pw_uid == 0 or owner.pw_name == ACCOUNT:
        raise ValueError("Choose the regular SSH account as the deployment owner")
    before = association()
    try:
        worker = pwd.getpwnam(ACCOUNT)
    except KeyError:
        run("useradd", "--system", "--user-group", "--no-create-home", "--home-dir", "/nonexistent",
            "--shell", "/usr/sbin/nologin", ACCOUNT)
        worker = pwd.getpwnam(ACCOUNT)
    if (worker.pw_uid == 0 or worker.pw_gid == 0 or worker.pw_shell != "/usr/sbin/nologin"
            or grp.getgrgid(worker.pw_gid).gr_name != ACCOUNT):
        raise ValueError("Unexpected selection-policy service account")
    policies = STATE/"policy"
    policies.mkdir(mode=0o755, exist_ok=True)
    if not stat.S_ISDIR(policies.lstat().st_mode):
        raise ValueError("Unexpected policy directory")
    os.chown(policies, owner.pw_uid, worker.pw_gid)
    os.chmod(policies, 0o755)
    # The ordinary account creates or preserves its policy. Root never writes
    # through paths inside the operator-writable directory.
    updater = (HERE/"update-selector.py").read_text()
    subprocess.run(
        ["/usr/bin/python3", "-I", "-c", updater, "--initialize"], input=(HERE/"lighting-wifi").read_bytes(),
        stdout=subprocess.PIPE, check=True, timeout=6, user=owner.pw_uid, group=owner.pw_gid,
        extra_groups=(), cwd="/", env={"PATH": "/usr/bin:/bin", "LC_ALL": "C"},
    )
    files = [(Path("/usr/local/libexec/lighting-wifi"), HERE/"selector_service.py", 0o755),
             (Path("/etc/systemd/system")/UNIT, HERE/UNIT, 0o644)]
    prior_active = subprocess.run(["systemctl", "is-active", "--quiet", UNIT]).returncode == 0
    backup_dir = Path("/var/backups/lighting-wifi")
    backup_dir.mkdir(mode=0o700, exist_ok=True)
    backup = backup_dir/datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    backup.mkdir(mode=0o700)
    for dest, _, _ in files:
        if dest.is_symlink():
            raise ValueError("Unexpected link at "+str(dest))
        if dest.exists():
            shutil.copy2(dest, backup/dest.name)
    if association() != before:
        raise RuntimeError("Wi-Fi association changed before installation")
    handover = False
    try:
        for dest, src, mode in files:
            replace(dest, src.read_bytes(), mode)
        run("systemctl", "daemon-reload")
        if association() != before:
            raise RuntimeError("Wi-Fi association changed before service handover")
        handover = True
        run("systemctl", "restart", UNIT)
        deadline = time.monotonic() + 12
        while True:
            current = (policies/"selector").lstat()
            revision = f"{current.st_ino}-{current.st_mtime_ns}"
            if stat.S_ISREG(current.st_mode) and ACCEPTED.is_file() and ACCEPTED.read_text() == revision:
                break
            if time.monotonic() >= deadline:
                raise RuntimeError("Service did not confirm the installed policy")
            time.sleep(.2)
        if association() != before or run("systemctl", "is-active", UNIT) != "active":
            raise RuntimeError("Service or Wi-Fi association changed during installation")
        run("systemctl", "enable", UNIT)
    except BaseException:
        if handover:
            run("systemctl", "stop", UNIT)
        for dest, _, _ in files:
            original = backup/dest.name
            if original.is_file():
                replace(dest, original.read_bytes(), stat.S_IMODE(original.stat().st_mode))
            else:
                dest.unlink(missing_ok=True)
        run("systemctl", "daemon-reload")
        if handover and prior_active:
            run("systemctl", "start", UNIT)
        raise
    print(f"Policy updates enabled for {operator}. Previous service files: {backup}")


if __name__ == "__main__":
    install_service(os.environ.get("SUDO_USER") if len(sys.argv) == 1 else sys.argv[1])
