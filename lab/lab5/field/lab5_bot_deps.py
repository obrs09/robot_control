"""Check the exact local executables used by the bot field kit."""
import os
from pathlib import Path
import shutil
import subprocess
import sys

from ament_index_python.packages import PackageNotFoundError, get_package_prefix


def missing():
    for program in ("tmux", "v4l2-ctl", "flock"):
        if shutil.which(program) is None:
            yield program
    for package, name in (("v4l2_camera", "v4l2_camera_node"), ("image_proc", "rectify_node"),
                          ("apriltag_ros", "apriltag_node")):
        try:
            binary = Path(get_package_prefix(package)) / "lib" / package / name
        except PackageNotFoundError:
            yield f"{package}/{name}"
            continue
        if not os.access(binary, os.X_OK):
            yield str(binary)
            continue
        with binary.open("rb") as f:
            if f.read(4) != b"\x7fELF":
                continue
        libraries = subprocess.run(["ldd", str(binary)], capture_output=True, text=True)
        for line in libraries.stdout.splitlines():
            if "not found" in line:
                yield f"{name} needs {line.split()[0]}"
        if libraries.returncode:
            yield f"cannot load {binary}: {libraries.stderr.strip()}"
    tmux = shutil.which("tmux")
    if tmux and subprocess.run([tmux, "-V"], capture_output=True).returncode:
        yield "tmux runtime libraries"


if __name__ == "__main__":
    problems = list(missing())
    if problems:
        print("Missing on this bot: " + ", ".join(problems), file=sys.stderr)
    sys.exit(bool(problems))
