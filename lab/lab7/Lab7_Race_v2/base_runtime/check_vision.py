"""Check the three mobile ROS vision executables and their shared libraries."""
import hashlib
import os
import platform
from pathlib import Path
import subprocess
import sys

from ament_index_python.packages import PackageNotFoundError, get_package_prefix


def missing():
    for package, name in (("v4l2_camera", "v4l2_camera_node"),
                          ("image_proc", "rectify_node"), ("apriltag_ros", "apriltag_node")):
        try:
            binary = Path(get_package_prefix(package)) / "lib" / package / name
        except PackageNotFoundError:
            yield f"missing package {package}"
            continue
        if not binary.is_file() or not os.access(binary, os.X_OK):
            yield f"missing executable {binary}"
            continue
        with binary.open("rb") as stream:
            if stream.read(4) != b"\x7fELF":
                continue
        result = subprocess.run(["ldd", str(binary)], capture_output=True, text=True,
                                env=dict(os.environ, LC_ALL="C"), timeout=10)
        if result.returncode:
            yield f"ldd failed for {name}: {result.stderr.strip()}"
        for line in result.stdout.splitlines():
            if "not found" in line:
                yield f"{name} needs {line.split()[0]}"


def extract(directory, target):
    manifest = (directory / "SHA256SUMS").read_text().splitlines()
    if not manifest:
        raise ValueError("Empty mobile runtime manifest")
    for line in manifest:
        checksum, name = line.split()
        if Path(name).name != name or not name.endswith("_arm64.deb"):
            raise ValueError("Invalid mobile runtime filename")
        package = directory / name
        if hashlib.sha256(package.read_bytes()).hexdigest() != checksum:
            raise ValueError(f"Damaged mobile runtime package: {name}")
        subprocess.run(["dpkg-deb", "-x", str(package), str(target)], check=True, timeout=60)


def configure(directory):
    """Enable the Lab 5 user-space libraries only on a compatible base."""
    errors = list(missing())
    if not errors:
        return "existing ROS environment"
    release = platform.freedesktop_os_release()
    if (release.get("ID") != "ubuntu" or release.get("VERSION_CODENAME") != "jammy"
            or platform.machine().lower() not in ("aarch64", "arm64")):
        raise RuntimeError(", ".join(errors) + ". Offline vision requires Ubuntu 22.04 arm64. "
                           "Supply compatible camera packages via mobile.ros_setup.")
    import fcntl
    root = directory.parent / ".base-vision"
    with (directory / ".extract.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if not (root / ".ready").exists():
            root.mkdir(exist_ok=True)
            extract(directory / "jammy-arm64", root)
            (root / ".ready").touch()
    ros = root / "opt/ros/humble"
    for key, paths in {
        "AMENT_PREFIX_PATH": [ros],
        "LD_LIBRARY_PATH": [ros / "lib", ros / "lib/aarch64-linux-gnu", root / "usr/lib/aarch64-linux-gnu"],
        "PYTHONPATH": [ros / "local/lib/python3.10/dist-packages", ros / "lib/python3.10/site-packages"]
    }.items():
        os.environ[key] = os.pathsep.join([*(str(p) for p in paths), *filter(None, [os.environ.get(key)])])
    errors = list(missing())
    if errors:
        raise RuntimeError("Base camera check after loading Lab 5 runtime: " + ", ".join(errors))
    return "Lab 5 offline overlay (Ubuntu 22.04 arm64)"


if __name__ == "__main__":
    if len(sys.argv) != 6 or sys.argv[1] not in ("__inspect", "__agent", "__camera") or sys.argv[2] != "base":
        sys.exit("Use run_base_only.py or run_lab7.py from the master")
    directory = Path(__file__).resolve().parent
    try:
        os.environ["LAB7_BASE_VISION"] = configure(directory)
    except Exception as exc:
        sys.exit(f"Base vision preparation failed: {exc}")
    script = Path.cwd() / "run_lab7.py" if sys.argv[-1] == "base-only" else directory.parent / "run_lab7.py"
    os.execv(sys.executable, [sys.executable, "-u", str(script), *sys.argv[1:]])
