"""Install the field access point on this robot while it is connected at home."""
import configparser
import argparse
import os
import pwd
from pathlib import Path
import secrets
import shutil
import subprocess
import tempfile
import uuid
from install_selector import install_service

FIELD = "4b893858-5b33-4e71-9350-7d4371abfa20"


def run(*args):
    return subprocess.check_output(args, text=True).strip()


def main():
    if os.geteuid() != 0:
        raise SystemExit("Run with sudo while connected to the home Wi-Fi")
    parser = argparse.ArgumentParser()
    parser.add_argument("--operator", default=os.environ.get("SUDO_USER"),
                        help="regular SSH account that will publish selector updates")
    operator = parser.parse_args().operator
    if not operator:
        operator = pwd.getpwuid(Path(__file__).resolve().parent.stat().st_uid).pw_name
    if pwd.getpwnam(operator).pw_uid == 0:
        raise SystemExit("When installing directly as root, specify --operator with the regular SSH account")
    os.umask(0o077)
    active = run("nmcli", "-t", "-f", "UUID,DEVICE", "connection", "show", "--active")
    home = next((line.split(":")[0] for line in active.splitlines() if line.endswith(":wlan0")), None)
    if not home or home == FIELD:
        raise SystemExit("Connect wlan0 to the desired home network before installing")
    home = str(uuid.UUID(home))
    if not shutil.which("dnsmasq"):
        raise SystemExit("NetworkManager shared mode requires dnsmasq-base")
    folder = Path("/etc/lighting-console")
    folder.mkdir(exist_ok=True)
    keyfile = Path("/etc/NetworkManager/system-connections/LightingRobot-field.nmconnection")
    if keyfile.exists():
        existing = configparser.ConfigParser(interpolation=None)
        existing.read(keyfile)
        if existing.get("connection", "uuid") != FIELD:
            raise SystemExit("Another profile already uses the requested filename")
    else:
        profile = configparser.ConfigParser(interpolation=None)
        profile["connection"] = dict(id="LightingRobot-field", uuid=FIELD, type="wifi",
                                     autoconnect="false", **{"interface-name": "wlan0"})
        profile["wifi"] = dict(ssid="LightingRobot", mode="ap", band="bg", channel="6")
        profile["wifi-security"] = {"key-mgmt": "wpa-psk", "proto": "rsn;",
                                    "psk": secrets.token_urlsafe(18)}
        profile["ipv4"] = {"method": "shared", "address1": "192.168.50.1/24", "never-default": "true"}
        profile["ipv6"] = {"method": "disabled"}
        with keyfile.open("x") as output:
            profile.write(output, space_around_delimiters=False)
    run("nmcli", "connection", "load", str(keyfile))
    with tempfile.NamedTemporaryFile(mode="w", dir=folder, delete=False) as output:
        try:
            output.write(f"HOME_UUID={home}\nFIELD_UUID={FIELD}\n")
            output.flush()
            os.fsync(output.fileno())
            os.replace(output.name, folder/"wifi.conf")
        finally:
            Path(output.name).unlink(missing_ok=True)
    install_service(operator)
    print("Home and field profiles ready.")


if __name__ == "__main__":
    main()
