#!/usr/bin/env python3
"""Start one Lab 7 attempt from one computer. Run with --help for setup."""
import argparse
import base64
import concurrent.futures
import hashlib
import io
import json
import math
import os
from pathlib import Path
import queue
import re
import shlex
import signal
import subprocess
import sys
import tarfile
import threading
import time
import uuid


ROLES = ("a", "b", "c", "base")
PREFIX = "LAB7_EVENT "
HEARTBEAT_TIMEOUT = 7.0
STOP_TIMEOUT = 8.0
TABLE_MEMORY = Path("calibration/table_tags.json")


def event(kind, **values):
    try:
        print(PREFIX + json.dumps({"kind": kind, **values}), flush=True)
    except (OSError, ValueError):
        # A broken SSH output must not interrupt local shutdown.
        pass


def log(text):
    print(text, file=sys.stderr, flush=True)


def project_inputs(project, args, course_name="my_route.yaml"):
    try:
        import yaml
    except ImportError as exc:
        raise RuntimeError("The master needs Python with PyYAML (Ubuntu package python3-yaml).") from exc

    selected = (project / course_name).resolve()
    selected.relative_to(project)
    route_path = selected
    route = yaml.safe_load(selected.read_bytes())
    profile = {}
    if "base_route" in route:
        profile = route
        route_path = (selected.parent / profile["base_route"]).resolve()
        route_path.relative_to(project)
        route = yaml.safe_load(route_path.read_bytes())
    course_path = (route_path.parent / route["base_course"]).resolve()
    course_path.relative_to(project)
    course = yaml.safe_load(course_path.read_bytes())
    members = {selected, route_path, course_path, project / "check_course.py"}
    if getattr(args,"base_only",False) and (project/"tag.py").is_file():
        members.add(project/"tag.py")
    if "field_geometry" in course:
        members.add((course_path.parent / course["field_geometry"]).resolve())
    for path in (project / "src").rglob("*"):
        if path.is_file() and not any(p in {".git", "__pycache__", ".pytest_cache", "build", "install", "log"} for p in path.relative_to(project).parts):
            if path.suffix not in {".pyc", ".pyo"}:
                members.add(path)
    settings = {}
    if not getattr(args, "base_only", False):
        defaults = {**course["arm_defaults"], **profile.get("arm_defaults", {})}
        settings = {k: {**defaults, **profile.get("stations", {}).get(k, {}), **course["stations"][k]} for k in ROLES[:-1]}
    record = getattr(args, "record_tags", None)
    if record:
        args.table_memory_path = course_path.parent / TABLE_MEMORY
        if getattr(args, "base_only", False):
            raise ValueError("Recording table tags cannot run in base-only mode")
        if record != "all":
            settings = {record: settings[record]}
        if any(st["target_mode"] != "stereo" for st in settings.values()):
            raise ValueError("Only stereo stations can record table tags")
    else:
        settings["base"] = {**course["mobile"], **profile.get("mobile", {}), **route.get("mobile", {})}
        runtime = project / "base_runtime"
        if not settings["base"].get("existing_mobile_sensors", False) and runtime.is_dir():
            members.update([runtime / "check_vision.py", runtime / "jammy-arm64" / "SHA256SUMS"])
            members.update((runtime / "jammy-arm64").glob("*.deb"))
        memory = course_path.parent / TABLE_MEMORY
        if not getattr(args, "base_only", False) and memory.is_file():
            members.add(memory)
    endpoints = {}
    for role, st in settings.items():
        host = getattr(args, role) or st.get("ssh_host", "")
        if not isinstance(host, str) or not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.@:-]*", host):
            raise ValueError(f"Set --{role} USER@COMPUTER (or local), or set ssh_host under "
                             + ("mobile" if role == "base" else "stations." + role))
        if host == "local" and not sys.platform.startswith("linux"):
            raise ValueError(f"{role}: local requires an Ubuntu ROS host. Specify its SSH login instead.")
        setups = st.get("ros_setup", [])
        if isinstance(setups, str):
            setups = [setups]
        if not isinstance(setups, list) or not all(isinstance(p, str) and p for p in setups):
            raise ValueError(f"{role}: ros_setup must be a path or list of paths")
        endpoints[role] = (host, tuple(setups))
        file_keys = ("camera_yaml",) if role == "base" else ("left_yaml", "right_yaml", "left_tag_params", "right_tag_params")
        for key in file_keys:
            value = st.get(key)
            if value and value not in ("auto", "course") and not str(value).startswith(("~", "/")):
                path = (course_path.parent / value).resolve()
                path.relative_to(project)
                if path.is_file():
                    members.add(path)
    return endpoints, members


def check_local_route(project, course_name, *, straight=False, west=None, from_tag=None):
    """Reject impossible routes before SSH when the master has NumPy."""
    original = sys.path[:]
    try:
        sys.path[:0] = [str(project / "src" / p) for p in ("lab7_competition", "lab6_pick_place")]
        try:
            from lab7_competition.course import Course
        except ImportError:
            log("base: local route checker unavailable. Checking on the rover.")
            return
        course = Course(project / course_name, base_only=True, straight_test=straight,west_run_m=west,from_tag=from_tag)
        if straight and course.route:
            poses=course.mobile.get('tag_world_poses',{})
            log("base: field tags (m) " + "  ".join(f"{k}={v[:2]}" for k,v in poses.items() if k in ('1','4')))
            leg=course.route.legs[0]
            if len(leg)>6:
                log("base: A approach " + "  ".join(f"{s.number}.{s.kind}={s.value}" for s in leg[:7]))
    finally:
        sys.path[:] = original


def make_bundle(project, members, *, split=False, straight_profile=None, west=None, from_tag=None):
    contents = {}
    for path in members:
        path.resolve().relative_to(project)
        contents[path.relative_to(project).as_posix()] = path.read_bytes()
    contents["run_lab7.py"] = Path(__file__).resolve().read_bytes()
    if straight_profile:
        import yaml
        # Change only the deployed route snapshot. Do not edit the operator's YAML.
        selected = yaml.safe_load(contents[straight_profile])
        key = (Path(straight_profile).parent / selected.get("base_route", straight_profile))
        route_name = (project / key).resolve().relative_to(project).as_posix()
        route = yaml.safe_load(contents[route_name])
        route.setdefault("mobile", {})["straight_test"] = True
        if west is not None:
            route["mobile"]["west_run_m"] = west
        if from_tag is not None:
            route["mobile"]["resume_tag"] = str(from_tag)
        contents[route_name] = yaml.safe_dump(route, sort_keys=False).encode("utf-8")
    if split:
        return base_bundles(contents)
    return archive(contents)


def base_bundles(contents):
    """Build an immutable, directly runnable ament Python overlay on the master."""
    import gzip
    runtime = {"base-runtime-v1": b"1"}
    view = {}
    for name, data in contents.items():
        if name.startswith(("base_runtime/", "src/create_msgs/")):
            runtime[name] = data
            continue
        if name.startswith("src/lab7_competition/"):
            rel = name[len("src/lab7_competition/"):]
            if rel == "package.xml" or rel.startswith(("launch/", "config/")):
                view["py_prefix/share/lab7_competition/" + rel] = data
        if (not name.startswith("src/") or name.startswith(("src/lab7_competition/",
                "src/lab6_pick_place/lab6_vision/", "src/lab6_pick_place/lab6_vacuum/"))
                or name.endswith((".yaml", ".yml"))):
            view[name] = data
    view["py_prefix/share/ament_index/resource_index/packages/lab7_competition"] = b""
    for name, module, func in (("race", "mission_node", "main"),
                               ("avoidance", "obstacle_avoidance_light", "main"),
                               ("drive_mux", "lab5_safe_mux", "tag_turn_main")):
        view["py_prefix/lib/lab7_competition/" + name] = (
            f"#!/usr/bin/python3\nfrom lab7_competition.{module} import {func}\n{func}()\n"
        ).encode()
    return archive(runtime), gzip.compress(archive(view), compresslevel=3, mtime=0)


def archive(contents):
    buffer = io.BytesIO()
    with tarfile.open(fileobj=buffer, mode="w") as tar:
        for name, data in sorted(contents.items()):
            info = tarfile.TarInfo(name)
            info.mode = 0o755 if name.endswith((".py", ".sh")) or name.startswith("py_prefix/lib/") else 0o644
            info.size = len(data)
            tar.addfile(info, io.BytesIO(data))
    return buffer.getvalue()


RECEIVE = r"""
import fcntl, hashlib, io, os, pathlib, sys, tarfile
digest, cache = sys.argv[1:3]
data = sys.stdin.buffer.read()
if hashlib.sha256(data).hexdigest() != digest:
    raise SystemExit("Incomplete Lab 7 transfer")
root = pathlib.Path.home() / ".cache" / "lab7-oneclick" / cache
settings = sys.argv[3:] == ["settings"]
if settings:
    if not (root / ".extracted").is_file() or not (root / "base-runtime-v1").is_file():
        print("LAB7_MISS")
        sys.exit(0)
    code = root
    root = code / "settings" / digest
root.mkdir(parents=True, exist_ok=True)
with (root / ".extract.lock").open("a") as lock:
    fcntl.flock(lock, fcntl.LOCK_EX)
    if not (root / ".extracted").exists():
        with tarfile.open(fileobj=io.BytesIO(data)) as tar:
            for item in tar:
                target = (root / item.name).resolve()
                target.relative_to(root.resolve())
                if not item.isfile():
                    raise ValueError("Unexpected archive member")
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_bytes(tar.extractfile(item).read())
                target.chmod(item.mode & 0o755)
        (root / ".extracted").touch()
if settings:
    if not (root / "run_lab7.py").is_file() or not (root / "py_prefix/lib/lab7_competition/race").is_file():
        raise SystemExit("Incomplete base source snapshot")
    print("LAB7_PYTHON")
"""

ENVIRONMENT = r"""
set -e
lab7_view="$HOME/.cache/lab7-oneclick/$1"
lab7_root="$HOME/.cache/lab7-oneclick/${1%/settings/*}"
cd "$lab7_root"
mode="$2"; role="$3"; run="$4"; domain="$5"; scope="$6"; lab7_course="$7"
shift 7
source /opt/ros/humble/setup.bash
if [[ "$role" == base && $# == 0 && -f "$HOME/create_ws/install/setup.bash" ]]; then
    source "$HOME/create_ws/install/setup.bash"
fi
if [[ $# == 0 && -f "$HOME/Desktop/student/install/setup.bash" ]]; then
    source "$HOME/Desktop/student/install/setup.bash"
fi
for setup in "$@"; do
    case "$setup" in '~/'*) setup="$HOME/${setup:2}";; esac
    source "$setup"
done
if [[ "$scope" == base-only ]]; then
    # The rover normally provides these generated message bindings via create_ws.
    if [[ "$mode" != __camera ]] && ! /usr/bin/python3 -c 'from create_msgs.msg import Bumper; assert hasattr(Bumper(), "is_light_left")' 2>/dev/null; then
        (
            flock -x 9
            if [[ ! -f .messages-built || ! -f install/local_setup.bash ]]; then
                echo "base: missing Create messages, building create_msgs once" >&2
                if ! colcon build --base-paths src/create_msgs --packages-select create_msgs > build.log 2>&1; then
                    tail -n 30 build.log >&2; exit 1
                fi
                touch .messages-built
            fi
        ) 9>.build.lock
        source install/local_setup.bash
    fi
    export AMENT_PREFIX_PATH="$lab7_view/py_prefix:${AMENT_PREFIX_PATH:-}"
    export PYTHONPATH="$lab7_view/src/lab7_competition:$lab7_view/src/lab6_pick_place:${PYTHONPATH:-}"
    export PYTHONDONTWRITEBYTECODE=1 LAB7_BASE_SOURCE="$lab7_view"
elif [[ "$mode" == __inspect ]]; then
    (
        flock -x 9
        if [[ ! -f .built || ! -f install/setup.bash ]]; then
            if ! colcon build --symlink-install --base-paths src > build.log 2>&1; then
                tail -n 30 build.log >&2; exit 1
            fi
            touch .built
        fi
    ) 9>.build.lock
fi
if [[ "$scope" != base-only ]]; then source install/setup.bash; fi
export ROS_DOMAIN_ID="$domain" ROS_LOCALHOST_ONLY=0
if [[ "$scope" == record-tags ]]; then export ROS_LOCALHOST_ONLY=1; fi
if [[ "$mode" == __camera ]]; then
    export LAB7_LOCK_DOMAIN="$domain" ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="$((30 + $$ % 60))"
fi
cd "$lab7_view"
if [[ "$role" == base && -f "$lab7_root/base_runtime/check_vision.py" ]]; then
    exec /usr/bin/python3 -u "$lab7_root/base_runtime/check_vision.py" "$mode" "$role" "$run" "$lab7_course" "$scope"
fi
exec /usr/bin/python3 -u "$lab7_view/run_lab7.py" "$mode" "$role" "$run" "$lab7_course" "$scope"
"""


def transport(host, command):
    if host == "local":
        return command
    return ["ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
            "-o", "ConnectTimeout=8", "-o", "ServerAliveInterval=2", "-o", "ServerAliveCountMax=3",
            host, shlex.join(command)]


def worker_command(endpoint, cache, mode, role, run, domain, course_name="my_route.yaml", *, base_only=False, record=False):
    if record and (base_only or role not in ROLES[:-1] or mode != "__inspect"):
        raise ValueError("Table recording only supports camera station inspection")
    if base_only and role != "base":
        raise ValueError("A base-only test can start only the base worker")
    host, setups = endpoint
    scope = "base-only" if base_only else "collection"
    if record:
        scope = "record-tags"
    return transport(host, ["bash", "-c", ENVIRONMENT, "lab7", cache, mode, role, run, str(domain), scope, course_name, *setups])


def checked(command, timeout, payload=None):
    result = subprocess.run(command, input=payload, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=timeout)
    if result.returncode:
        raise RuntimeError((result.stderr or result.stdout).decode(errors="replace")[-3200:].strip()
                           or f"Process returned {result.returncode}")
    return result.stdout.decode(errors="replace")


def check_base_packages(course):
    if os.environ.get("LAB7_BASE_SOURCE"):
        from ament_index_python.packages import get_package_prefix
        from create_msgs.msg import Bumper
        from lab7_competition import mission_node, obstacle_avoidance_light, lab5_safe_mux
        root = Path(os.environ["LAB7_BASE_SOURCE"])
        prefix = root / "py_prefix"
        if (Path(get_package_prefix("lab7_competition")).resolve() != prefix.resolve()
                or not hasattr(Bumper(), "is_light_left")):
            raise RuntimeError("Wrong Lab 7 overlay or incompatible create_msgs. Check mobile.ros_setup")
        for name, module in (("race", mission_node), ("avoidance", obstacle_avoidance_light),
                             ("drive_mux", lab5_safe_mux)):
            Path(module.__file__).resolve().relative_to((root / "src").resolve())
            if not os.access(prefix / "lib/lab7_competition" / name, os.X_OK):
                raise RuntimeError(f"Missing executable in base source snapshot: {name}")
    if not course.mobile.get("existing_mobile_sensors", False):
        from ament_index_python.packages import get_package_share_directory
        from lab7_competition.course import mobile_camera_file
        for package in ("create_bringup", "v4l2_camera", "image_proc", "apriltag_ros"):
            get_package_share_directory(package)
        mobile_camera_file(course, Path(get_package_share_directory("lab7_competition")) / "config")


def inspect_role(role, course_name, *, base_only=False, record=False, run=None):
    from ament_index_python.packages import get_package_share_directory
    from lab7_competition.course import Course

    course = Course(Path(course_name), base_only=base_only)
    if not base_only and not record and not all(st.get("robot_ip") for st in course.stations.values()):
        raise ValueError("The three stations need robot_ip in the course")
    if role == "base":
        check_base_packages(course)
        event("INSPECTED", files={}, vision=os.environ.get("LAB7_BASE_VISION", "configured environment"))
        return
    from lab6_vision.files import stereo_files
    from lab7_competition.station_tags import station_tag_parameters
    from lab6_vision.geometry import load_individual_calibration
    from lab7_competition.table_memory import binding, saved_pair
    if not record:
        get_package_share_directory("xarm_api")
    st = course.stations[role]
    if record and st["target_mode"] != "stereo":
        raise ValueError(f"{role}: stereo required")
    samples = {}
    receipt = {}
    if st["target_mode"] == "stereo":
        get_package_share_directory("v4l2_camera")
        config = Path(get_package_share_directory("lab7_competition")) / "config"
        intrinsics = stereo_files(st, "yaml", config, relative_to=course.hardware_dir)
        memory = None if record else saved_pair(role, st, intrinsics, config, course.hardware_dir)
        if memory is None:
            for package in ("image_proc", "apriltag_ros"):
                get_package_share_directory(package)
        tags = stereo_files(st, "tag_params", config, relative_to=course.hardware_dir)
        for side, path in intrinsics.items():
            if st.get(side + "_yaml") == "auto" and path == (config / ("ost_" + side + ".yaml")).resolve():
                raise ValueError(f"{role}/{side}: auto found only the bundled example. Supply this camera's "
                                 f"~/Desktop/calibration/{side}/{side}.yaml or set {side}_yaml explicitly.")
            load_individual_calibration(path)
            station_tag_parameters(tags[side], role, side, int(st["tag_id"]), st["tag_size_m"])
            samples[side] = {"path": str(path), "data": base64.b64encode(path.read_bytes()).decode("ascii")}
        if record:
            ref = binding(role, st, intrinsics, config, course.hardware_dir)
            receipt["record"] = capture_table(role, course, ref, run)
        else:
            receipt["table_tags"] = "saved" if memory is not None else "live"
    event("INSPECTED", files=samples, **receipt)


def cache_name(digest, endpoint):
    setup_key = hashlib.sha256(json.dumps(endpoint[1]).encode()).hexdigest()[:10]
    return digest + "-" + setup_key


def sync_base(endpoint, code, settings):
    """Only the camera runtime and generated message dependencies are persistent."""
    host = endpoint[0]
    digest = hashlib.sha256(code).hexdigest()
    cache = cache_name(digest, endpoint)
    key = hashlib.sha256(settings).hexdigest()
    probe = transport(host, ["/usr/bin/python3", "-c", RECEIVE, key, cache, "settings"])
    log(f"base: syncing Python + YAML ({len(settings):,} bytes, {key[:10]}) to {host} ...")
    status = checked(probe, 75, settings).strip().splitlines()[-1:]
    if status == ["LAB7_MISS"]:
        log(f"base: sending shared runtime ({len(code):,} bytes) once ...")
        checked(transport(host, ["/usr/bin/python3", "-c", RECEIVE, digest, cache]), 75, code)
        status = checked(probe, 75, settings).strip().splitlines()[-1:]
    if status != ["LAB7_PYTHON"]:
        raise RuntimeError("Base did not confirm the configuration upload")
    return cache + "/settings/" + key, True


def prepare(endpoints, bundle, run, domain, output, course_name="my_route.yaml", *, base_only=False, record_path=None,
            start_after=False):
    recording = record_path is not None
    if recording and (base_only or not endpoints or set(endpoints) - set(ROLES[:-1])):
        raise ValueError("Only table camera stations can record")
    if base_only and set(endpoints) != {"base"}:
        raise ValueError("A base-only test accepts just the base endpoint")
    split = base_only and isinstance(bundle, tuple)
    if split:
        cache, built = sync_base(endpoints["base"], *bundle)
        caches = {"base": cache}
        if built:
            log("base: running Lab 7 directly from Python source. No project build.")
            if start_after:
                # The single base worker checks the course, packages and camera
                # before opening hardware. Avoid a separate ROS process on warm runs.
                log("base: checking route and sensors in the base worker ...")
                return caches
    else:
        digest = hashlib.sha256(bundle).hexdigest()
        caches = {role: cache_name(digest, ep) for role, ep in endpoints.items()}

    def prepare_role(role):
        ep = endpoints[role]
        cache = caches[role]
        if not split:
            log(f"{role}: sending project to {ep[0]} ...")
            checked(transport(ep[0], ["/usr/bin/python3", "-c", RECEIVE, digest, cache]), 75, bundle)
        build_dir = cache.split("/settings/")[0]
        if not split or not built:
            log(f"{role}: preparing ROS packages. Remote log: ~/.cache/lab7-oneclick/{build_dir}/build.log")
        report = checked(worker_command(ep, cache, "__inspect", role, run, domain, course_name,
                                        base_only=base_only, record=recording), 900)
        records = [json.loads(line[len(PREFIX):]) for line in report.splitlines() if line.startswith(PREFIX)]
        if len(records) != 1 or records[0].get("kind") != "INSPECTED":
            raise RuntimeError("No calibration/preflight receipt")
        for side, item in records[0]["files"].items():
            if side not in ("left", "right"):
                raise ValueError("Unknown calibration side")
            dest = output / "calibration" / role
            dest.mkdir(parents=True, exist_ok=True)
            (dest / (side + ".yaml")).write_bytes(base64.b64decode(item["data"], validate=True))
            log(f"{role}/{side}: {item['path']} -> {dest / (side + '.yaml')}")
        if recording:
            item = records[0]["record"]
            if item["binding"]["station"] != role or item["samples"] < 8 or set(item["camera_from_base"]) != {"left", "right"}:
                raise ValueError("Incomplete or mismatched table record")
            log(f"{role}: captured {item['samples']} stable stereo pairs.")
            return item
        if "vision" in records[0]:
            log(f"{role}: camera packages = {records[0]['vision']}")
        if "table_tags" in records[0]:
            log(f"{role}: table tags = {records[0]['table_tags']}")
        log(f"{role} @ {ep[0]}: prepared.")

    errors = []
    received = {}
    with concurrent.futures.ThreadPoolExecutor(max_workers=len(endpoints)) as pool:
        pending = {pool.submit(prepare_role, role): role for role in endpoints}
        for future in concurrent.futures.as_completed(pending):
            try:
                received[pending[future]] = future.result()
            except Exception as exc:
                errors.append(f"{pending[future]}: {exc}")
    if errors:
        message = "Recording failed. No table records changed." if recording else "Preparation failed before starting any hardware:"
        raise RuntimeError(message + "\n" + "\n".join(errors))
    if recording:
        previous = {}
        if record_path.exists() and set(received) != set(ROLES[:-1]):
            previous = json.loads(record_path.read_bytes())
            if not isinstance(previous, dict):
                raise ValueError("Invalid old table record. Re-record all stations together.")
        data = json.dumps({**previous, **received}, indent=2, sort_keys=True, allow_nan=False) + "\n"
        record_path.parent.mkdir(parents=True, exist_ok=True)
        tmp = record_path.with_suffix("." + run + ".tmp")
        try:
            tmp.write_text(data, encoding="utf-8")
            tmp.replace(record_path)
        finally:
            tmp.unlink(missing_ok=True)
        log(f"Saved table calibration: {record_path}")
    return caches


def receive_lines(role, stream, inbox):
    try:
        for line in stream:
            inbox.put((role, line.rstrip("\r\n")))
    finally:
        inbox.put((role, None))


def send(proc, command):
    try:
        proc.stdin.write(command + "\n")
        proc.stdin.flush()
        return True
    except (BrokenPipeError, OSError, ValueError):
        return False


def supervise(commands, output, ready_timeout, run_timeout):
    inbox = queue.Queue()
    peers = {}
    ready = set()
    stopped = {}
    closed = set()
    peer_errors = set()
    started = finished = False
    deadline = time.monotonic() + ready_timeout
    next_ping = 0.0

    def read_message(timeout):
        try:
            role, line = inbox.get(timeout=timeout)
        except queue.Empty:
            return None, {}
        if line is None:
            closed.add(role)
            return role, {"kind": "EOF"}
        if not line.startswith(PREFIX):
            journal.write(f"[{role}] {line}\n")
            log(f"[{role}] {line}")
            return role, {}
        try:
            message = json.loads(line[len(PREFIX):])
            if not isinstance(message, dict) or not isinstance(message.get("kind"), str):
                raise ValueError("worker event has no kind")
        except ValueError as exc:
            message = {"kind": "ERROR", "detail": f"Invalid worker event: {exc}"}
        if message["kind"]=="TAG_IMAGE" and role=="base":
            try:
                step=int(message["step"])
                data=base64.b64decode(message.pop("png"),validate=True)
                if not data.startswith(b"\x89PNG\r\n\x1a\n") or len(data)>12000000:
                    raise ValueError("Invalid image")
                path=output/f"step_{step}_camera.png"
                path.write_bytes(data)
                log(f"[base] checkpoint image {path}")
            except (ValueError,KeyError,TypeError,OSError) as exc:
                log(f"[base] Could not save checkpoint image: {exc}")
            return role,{}
        journal.write(f"[{role}] {line}\n")
        detail=message.get("detail")
        if message["kind"]=="MISSION" and isinstance(detail,dict) and detail.get("event")=="base_trace":
            return role,message
        if isinstance(detail,dict) and detail.get("event") in ("ir_pause","ir_blocked"):
            log(f"[base] {detail['event']} step {detail['number']} for {detail['paused_s']}s "
                f"IR={detail.get('ir_flags')} last={detail.get('last_hit')} "
                f"wheel_m={detail.get('wheel_m')} remaining_m={detail.get('remaining_m')}")
        else:
            log(f"[{role}] {message}")
        if message["kind"] in ("ERROR", "ABORTED"):
            peer_errors.add(role)
        if message["kind"] == "STOPPED":
            stopped[role] = message.get("confirmed") is True
        return role, message

    with (output / "session.log").open("x", encoding="utf-8", buffering=1) as journal:
        try:
            for role, command in commands.items():
                proc = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace", bufsize=1,
                                        start_new_session=True)
                peers[role] = proc
                threading.Thread(target=receive_lines, args=(role, proc.stdout, inbox), daemon=True).start()
            while not finished:
                now = time.monotonic()
                if now >= deadline:
                    missing = ", ".join(sorted(set(commands) - ready))
                    raise TimeoutError("Attempt timed out" if started else f"Readiness timed out: {missing}")
                if now >= next_ping:
                    for role, proc in peers.items():
                        if not send(proc, "PING"):
                            raise RuntimeError(f"{role}: control connection lost")
                    next_ping = now + 1.0
                role, message = read_message(0.15)
                kind = message.get("kind")
                if kind == "READY":
                    ready.add(role)
                elif kind in ("ERROR", "ABORTED", "EOF", "STOPPED"):
                    raise RuntimeError(f"{role}: {message}")
                elif kind == "FINISHED" and role == "base" and started:
                    finished = True
                if ready == commands.keys() and not started:
                    started = True
                    deadline = time.monotonic() + run_timeout
                    if not send(peers["base"], "START"):
                        raise RuntimeError("Start delivery unconfirmed")
        finally:
            for proc in peers.values():
                send(proc, "STOP")
            end = time.monotonic() + STOP_TIMEOUT + 17
            while time.monotonic() < end and set(peers) - closed:
                read_message(0.15)
            for role, proc in peers.items():
                try:
                    proc.stdin.close()
                except (OSError, ValueError):
                    pass
                if proc.poll() is None:
                    try:
                        proc.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        proc.terminate()
                        try:
                            proc.wait(timeout=3)
                        except subprocess.TimeoutExpired:
                            proc.kill()
                            proc.wait()
                proc.stdout.close()
                if proc.returncode != 0:
                    peer_errors.add(role)
            unknown = [r for r in peers if stopped.get(r) is not True]
            if unknown:
                log("STOP NOT CONFIRMED: " + ", ".join(unknown) + ". Check those devices at the lab.")
    if not finished or unknown or peer_errors:
        raise RuntimeError(f"Attempt or final stop not confirmed (worker errors: {sorted(peer_errors)}). "
                           f"See {output / 'session.log'}")
    log("FINISHED. Base stationary." if set(commands) == {"base"} else
        "FINISHED. Base stationary and all three arm STOP states confirmed.")


class ControlLink:
    """A local monotonic watchdog also works when the SSH connection stalls."""
    def __init__(self):
        self.last_ping = time.monotonic()
        self.stop = ""
        self.start = False
        self.buffer = b""
        for sig in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):
            signal.signal(sig, self.interrupted)

    def interrupted(self, sig, _frame):
        self.stop = "signal " + str(sig)

    def update(self):
        import select
        fd = sys.stdin.fileno()
        while not self.stop and select.select([fd], [], [], 0)[0]:
            data = os.read(fd, 4096)
            if not data:
                self.stop = "master disconnected"
                break
            self.buffer += data
            while b"\n" in self.buffer:
                item, self.buffer = self.buffer.split(b"\n", 1)
                if item.strip() == b"PING":
                    self.last_ping = time.monotonic()
                elif item.strip() == b"START":
                    self.start = True
                elif item.strip() == b"STOP":
                    self.stop = "master requested stop"
        if not self.stop and time.monotonic() - self.last_ping > HEARTBEAT_TIMEOUT:
            self.stop = "master heartbeat expired"


# PR_SET_PDEATHSIG makes a local ROS launch receive SIGINT if its worker is killed.
LAUNCH_CHILD = """
import ctypes, os, signal, sys
parent = int(sys.argv[1])
if ctypes.CDLL(None, use_errno=True).prctl(1, signal.SIGINT, 0, 0, 0) != 0:
    raise OSError("Cannot attach launch to its supervisor")
if os.getppid() != parent:
    raise SystemExit("Supervisor has exited")
os.execvp(sys.argv[2], sys.argv[2:])
"""


def launch_child(args, stream):
    return subprocess.Popen([sys.executable, "-c", LAUNCH_CHILD, str(os.getpid()), *args],
                            stdin=subprocess.DEVNULL, stdout=stream, stderr=subprocess.STDOUT,
                            start_new_session=True)


def base_launch_error(logfile):
    """A ROS child can die while its launch process is still running."""
    with logfile.open('rb') as stream:
        stream.seek(max(0, os.fstat(stream.fileno()).st_size - 131072))
        lines = stream.read().decode('utf-8', errors='replace').splitlines()
    problems = []
    for line in lines:
        if 'process has died' in line:
            problems.append(line.split(', cmd ', 1)[0][:160])
        elif 'what()' in line:
            problems.append(line[:500])
    if any('process has died' in p for p in problems):
        return ' | '.join(problems[:6])
    return ''


def close_children(children):
    def active(group):
        group.poll()
        try:
            os.killpg(group.pid, 0)
        except ProcessLookupError:
            return False
        return True

    for sig, wait in ((signal.SIGINT, 4.0), (signal.SIGTERM, 1.5), (signal.SIGKILL, 0.75)):
        alive = [p for p in children if active(p)]
        if not alive:
            return True
        for p in alive:
            try:
                os.killpg(p.pid, sig)
            except ProcessLookupError:
                pass
        end = time.monotonic() + wait
        while time.monotonic() < end and any(active(p) for p in alive):
            time.sleep(0.05)
    return not any(active(p) for p in children)


def capture_table(role, course, ref, run):
    """Camera-only worker. Do not create a Hardware instance or a motion agent."""
    import fcntl
    import rclpy
    from lab7_competition.table_memory import collect

    root = Path.home() / "lab7_runs" / "oneclick"
    folder = root / run
    folder.mkdir(parents=True, exist_ok=True)
    logfile = folder / (role + "-tags.log")
    command = ["ros2", "launch", "lab7_competition", "competition.launch.py", "role:=station",
               "station:=" + role, "config:=" + str(course.path), "record_tags:=true",
               "enable_motion:=false", "start_driver:=false", "prepare_driver:=false"]
    with (root / f"lock-{os.environ.get('ROS_DOMAIN_ID', '0')}-{role}").open("a") as lock, logfile.open("x") as stream:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        rclpy.init()
        node = rclpy.create_node("lab7_record_table_" + role)
        children = []
        try:
            children.append(launch_child(command, stream))
            return collect(node, role, ref, children[0])
        except Exception as exc:
            raise RuntimeError(f"{exc}. Camera log: {logfile}") from exc
        finally:
            stopped = close_children(children)
            node.destroy_node()
            rclpy.try_shutdown()
            if not stopped:
                raise RuntimeError(f"Could not confirm camera shutdown: {logfile}")


class Hardware:
    def __init__(self, role, course, node):
        from geometry_msgs.msg import PoseArray, Twist
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import Bool, String, UInt32
        from std_srvs.srv import Trigger

        self.node = node
        self.role = role
        self.cfg = course.mobile
        self.base_only = course.base_only
        self.tag_camera=None
        if role=="base" and self.base_only and self.cfg.get("straight_test"):
            from tag import CheckpointCamera
            self.tag_camera=CheckpointCamera(node,event)
        self.stations = {} if self.base_only else course.stations
        self.arms = {}
        self.objects = {}
        self.actions = {}
        self.last_odom = self.avoidance = self.receipt = self.lease = 0.0
        self.odom_stamp_ns = -1
        self.still_since = None
        self.terminal = ""
        self.emergency = False
        self.zero_pub = None
        self.Trigger, self.Twist, self.Bool = Trigger, Twist, Bool
        node.create_subscription(Bool, "/lab7/estop", self.on_estop, 10)
        watched = self.stations if role == "base" else (role,)
        if watched:
            from xarm_msgs.msg import RobotMsg
            from lab6_pick_place.action import PickPlace
            from rclpy.action import ActionClient
        for station in watched:
            ns = "/lab7/" + station
            node.create_subscription(RobotMsg, ns + "/ufactory/robot_states",
                                     lambda m, s=station: self.arms.update({s: (time.monotonic(), m)}),
                                     qos_profile_sensor_data)
            if role == "base":
                names = ["pick_place_cube"]
                if self.stations[station]["stage_at_start"]:
                    names.append("stage_cube")
                for name in names:
                    self.actions[ns + "/" + name] = ActionClient(node, PickPlace, ns + "/" + name)
                if self.stations[station]["target_mode"] == "stereo":
                    node.create_subscription(PoseArray, ns + "/table_objects",
                                             lambda m, s=station: self.on_objects(s, m), 10)
        if role == "base":
            node.create_subscription(Odometry, self.cfg["odom_topic"], self.on_odom, qos_profile_sensor_data)
            node.create_subscription(Bool, "/obstacle_avoidance/ready", self.on_avoidance, 10)
            if not self.base_only:
                node.create_subscription(UInt32, self.cfg["receipt_topic"], self.on_receipt, 10)
            node.create_subscription(Bool, "/lab7/drive_enabled", self.on_lease, 10)
            node.create_subscription(String, "/lab7/status", self.on_status, 10)
            self.start_service = node.create_client(Trigger, "/lab7/start")
            self.stop_service = node.create_client(Trigger, "/lab7/stop")
            self.estop_pub = None if self.base_only else node.create_publisher(Bool, "/lab7/estop", 10)
        else:
            from xarm_msgs.srv import SetInt16
            self.SetInt16 = SetInt16
            self.state_service = node.create_client(SetInt16, f"/lab7/{role}/ufactory/set_state")

    def fresh_stamp(self, stamp, max_age):
        age = self.node.get_clock().now().nanoseconds * 1e-9 - (stamp.sec + stamp.nanosec * 1e-9)
        return -0.05 <= age <= max_age

    def on_odom(self, msg):
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        if not self.fresh_stamp(stamp, 0.5) or stamp_ns <= self.odom_stamp_ns:
            return
        self.odom_stamp_ns = stamp_ns
        now = time.monotonic()
        v = msg.twist.twist
        if self.last_odom < now - 0.5:
            self.still_since = None
        self.last_odom = now
        if math.hypot(v.linear.x, v.linear.y) < 0.012 and abs(v.angular.z) < 0.045:
            if self.still_since is None:
                self.still_since = now
        else:
            self.still_since = None

    def on_objects(self, station, msg):
        if msg.header.frame_id == station + "_base" and self.fresh_stamp(msg.header.stamp, 0.8):
            if any(all(math.isfinite(v) for v in (p.position.x, p.position.y, p.position.z)) for p in msg.poses):
                self.objects[station] = time.monotonic()

    def on_estop(self, msg):
        self.emergency |= bool(msg.data)

    def on_avoidance(self, msg):
        self.avoidance = time.monotonic() if msg.data else 0.0

    def on_receipt(self, _msg):
        self.receipt = time.monotonic()

    def on_lease(self, _msg):
        self.lease = time.monotonic()

    def on_status(self, msg):
        item = json.loads(msg.data)
        phase = item.get("event")
        if self.tag_camera is not None:
            self.tag_camera.status(item)
        if phase in ("FINISHED", "ABORTED"):
            self.terminal = phase
        else:
            event("MISSION", detail=item)

    def arm_state(self, station):
        sample = self.arms.get(station)
        if sample and time.monotonic() - sample[0] <= 1.25:
            return sample[1]
        return None

    def missing(self):
        now = time.monotonic()
        missing = []
        for name in self.stations if self.role == "base" else (self.role,):
            state = self.arm_state(name)
            if state is None:
                missing.append(name + " arm feedback")
            elif state.err or state.state in (3, 4):
                raise RuntimeError(f"{name} controller paused/stopped/faulted: state={state.state}, error={state.err}")
            elif state.mode != 0 or state.state not in (0, 2):
                missing.append(name + " idle position mode")
        if self.role != "base":
            return missing
        if not self.start_service.service_is_ready() or not self.stop_service.service_is_ready():
            missing.append("competition services")
        if self.last_odom < now - 0.5 or self.still_since is None:
            missing.append("fresh stationary odometry")
        if self.avoidance < now - 0.65 or self.lease < now - 1.0:
            missing.append("base safety/controller heartbeat")
        if not self.base_only and self.cfg["receipt_mode"] == "sensor" and self.receipt < now - 1.5:
            missing.append("receipt sensor")
        for name, st in self.stations.items():
            if st["target_mode"] == "stereo" and self.objects.get(name, 0) < now - 0.8:
                missing.append(name + " fresh stereo cube")
        missing.extend(name for name, client in self.actions.items() if not client.server_is_ready())
        return missing

    def stop_hardware(self):
        import rclpy

        start = time.monotonic()
        end = start + STOP_TIMEOUT
        future = None
        self.still_since = None
        next_zero = start
        while time.monotonic() < end:
            if self.role == "base":
                now = time.monotonic()
                if now >= next_zero:
                    if self.terminal != "FINISHED":
                        if self.estop_pub is not None:
                            self.estop_pub.publish(self.Bool(data=True))
                        if future is None and self.stop_service.service_is_ready():
                            future = self.stop_service.call_async(self.Trigger.Request())
                    self.zero_pub.publish(self.Twist())
                    next_zero = now + 0.05
            elif future is None and self.state_service.service_is_ready():
                req = self.SetInt16.Request()
                req.data = 4
                start = time.monotonic()
                future = self.state_service.call_async(req)
            rclpy.spin_once(self.node, timeout_sec=0.05)
            now = time.monotonic()
            if self.role == "base":
                if (self.still_since is not None and self.still_since >= start and
                        now - self.still_since >= max(0.45, self.cfg["stationary_s"]) and self.last_odom >= now - 0.25):
                    # An abnormal run also needs an acknowledgement that the mission relinquished control.
                    if self.terminal in ("FINISHED", "ABORTED") or (future and future.done() and future.result().success):
                        return True
            elif future is not None and future.done() and future.result().ret == 0:
                sample = self.arms.get(self.role)
                if sample and sample[0] >= start and sample[1].state == 4:
                    return True
        return False


def agent(role, run, course_name, *, base_only=False):
    import fcntl
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from lab7_competition.course import Course

    course = Course(Path(course_name), base_only=base_only)
    if base_only:
        check_base_packages(course)
    run_dir = Path.home() / "lab7_runs" / "oneclick" / run
    run_dir.mkdir(parents=True, exist_ok=True)
    lock_path = run_dir.parent / f"lock-{os.environ.get('ROS_DOMAIN_ID', '0')}-{role}"
    lock = lock_path.open("a")
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("lab7_oneclick_" + role)
    link = ControlLink()
    hw = Hardware(role, course, node)
    children = []
    preparation = None
    owns_hardware = ready = started = terminal_sent = failed = False
    response = None
    start_requested_at = 0.0
    trigger_deadline = None
    logfile = run_dir / (role + ".log")
    with logfile.open("x", encoding="utf-8") as stream:
        try:
            end = time.monotonic() + 1.5
            while time.monotonic() < end:
                link.update()
                if link.stop:
                    raise RuntimeError(link.stop)
                rclpy.spin_once(node, timeout_sec=0.05)
            existing = set(node.get_node_names_and_namespaces())
            cfg = "config:=" + str(course.path)
            if role == "base":
                if (hw.start_service.service_is_ready() or hw.stop_service.service_is_ready() or
                        node.count_publishers(hw.cfg["cmd_vel_topic"])):
                    raise RuntimeError("An existing mission or velocity publisher already owns the base")
                hw.zero_pub = node.create_publisher(hw.Twist, hw.cfg["cmd_vel_topic"], 10)
                if not hw.cfg.get("existing_mobile_sensors", False):
                    sensors = ["ros2", "launch", "lab7_competition", "mobile_sensors.launch.py",
                               "lab7_course:=" + str(course.path)]
                    if node.count_publishers(hw.cfg["odom_topic"]):
                        sensors.append("start_base:=false")
                    if node.count_publishers("/camera/image_raw"):
                        sensors.append("start_camera:=false")
                    children.append(launch_child(sensors, stream))
                command = ["ros2", "launch", "lab7_competition", "competition.launch.py", "role:=base", cfg]
                if base_only:
                    command.append("base_only:=true")
            else:
                if any(ns == "/lab7/" + role and name in ("pick_place_server", "table_vision") for name, ns in existing):
                    raise RuntimeError(f"Existing station nodes already own {role}")
                command = ["ros2", "launch", "lab7_competition", "competition.launch.py", "role:=station",
                           "station:=" + role, cfg, "prepare_driver:=false"]
                if hw.state_service.service_is_ready():
                    command.append("start_driver:=false")
            children.append(launch_child([*command, "enable_motion:=true"], stream))
            owns_hardware = True
            event("ONLINE", log=str(logfile))
            next_report = next_log_check = 0.0
            while True:
                link.update()
                if link.stop:
                    if link.stop != "master requested stop":
                        raise RuntimeError(link.stop)
                    break
                rclpy.spin_once(node, timeout_sec=0.04)
                if hw.terminal and not terminal_sent:
                    event(hw.terminal)
                    terminal_sent = True
                    break
                if hw.emergency:
                    raise RuntimeError("Emergency stop received")
                if role == "base" and time.monotonic() >= next_log_check:
                    next_log_check = time.monotonic() + 1.0
                    problem = base_launch_error(logfile)
                    if problem:
                        raise RuntimeError(f"Base node failed: {problem}. See {logfile}")
                if any(p.poll() is not None for p in children):
                    raise RuntimeError("ROS launch exited; see " + str(logfile))
                now = time.monotonic()
                if role != "base" and preparation is None:
                    state = hw.arm_state(role)
                    if state is not None and (state.err or state.state in (3, 4)):
                        raise RuntimeError(f"Arm already paused/stopped/faulted: state={state.state}, error={state.err}")
                    if state is not None and state.state in (0, 2) and hw.state_service.service_is_ready():
                        preparation = launch_child(["ros2", "run", "lab7_competition", "arm_ready", "--ros-args",
                                                    "-r", "__ns:=/lab7/" + role], stream)
                if preparation is not None and preparation.poll() not in (None, 0):
                    raise RuntimeError("Arm preparation failed; see " + str(logfile))
                if not ready or (role == "base" and link.start and not started):
                    missing = hw.missing()
                    if role == "base" and link.start and not started:
                        if trigger_deadline is None:
                            trigger_deadline = now + 8.0
                        if missing and now > trigger_deadline:
                            raise RuntimeError("Lost readiness at start: " + ", ".join(missing))
                    if role != "base" and (preparation is None or preparation.poll() is None):
                        missing.append("arm initialization")
                    if missing and now >= next_report:
                        event("WAITING", for_inputs=missing)
                        next_report = now + 8.0
                    if not missing:
                        if not ready:
                            ready = True
                            event("READY")
                        if role == "base" and link.start and not started:
                            started = True
                            start_requested_at = now
                            response = hw.start_service.call_async(hw.Trigger.Request())
                if response is not None:
                    if response.done():
                        reply = response.result()
                        if not reply.success:
                            raise RuntimeError("Mission rejected start: " + reply.message)
                        event("STARTED")
                        response = None
                    elif now - start_requested_at > 5:
                        raise RuntimeError("Start call not acknowledged; it will not be retried")
                if ready:
                    watched = hw.stations if started else (() if role == "base" else (role,))
                    for name in watched:
                        state = hw.arm_state(name)
                        if state is None or state.err or state.state in (3, 4):
                            raise RuntimeError(name + ": arm feedback lost, paused, stopped or faulted")
                if started and hw.lease < now - 1.5:
                    raise RuntimeError("Mission heartbeat lost")
        except BaseException as exc:
            failed = True
            event("ERROR", detail=str(exc))
        finally:
            if preparation is not None and preparation.poll() is None:
                close_children([preparation])
            confirmed = False
            try:
                if owns_hardware:
                    confirmed = hw.stop_hardware()
            except Exception as exc:
                event("ERROR", detail="While stopping: " + str(exc))
            ended = close_children(children)
            event("STOPPED", confirmed=confirmed and ended,
                  detail=("odometry" if role == "base" else "driver STOP feedback") if confirmed else "not confirmed")
            if confirmed and ended and hw.tag_camera is not None:
                hw.tag_camera.send_images()
            node.destroy_node()
            rclpy.try_shutdown()
            lock.close()
    return int(failed or not confirmed or not ended)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) in (4, 5) and argv[0] in ("__agent", "__inspect", "__camera"):
        mode, role, run, course_name = argv[:4]
        scope = argv[4] if len(argv) == 5 else "collection"
        if (role not in ROLES or not re.fullmatch("[0-9a-f]{32}", run)
                or scope not in ("base-only", "collection", "record-tags") or (scope == "base-only" and role != "base")
                or (scope == "record-tags" and (mode != "__inspect" or role == "base"))
                or course_name not in ("my_route.yaml", "race_profile.yaml", "race_v2.yaml")):
            raise ValueError("Invalid worker arguments")
        if mode == "__camera":
            if role!="base" or scope!="base-only":
                raise ValueError("Camera check requires base-only mode")
            from tag import probe
            probe(run,int(os.environ["LAB7_LOCK_DOMAIN"]))
            return 0
        if mode == "__inspect":
            inspect_role(role, course_name, base_only=scope == "base-only", record=scope == "record-tags", run=run)
            return 0
        return agent(role, run, course_name, base_only=scope == "base-only")
    def interrupt_master(_signal, _frame):
        raise KeyboardInterrupt

    for sig in ("SIGHUP", "SIGTERM"):
        if hasattr(signal, sig):
            signal.signal(getattr(signal, sig), interrupt_master)
    here = Path(__file__).resolve().parent
    default = here if (here / "my_route.yaml").is_file() else Path.cwd()
    parser = argparse.ArgumentParser(description=__doc__, epilog=(
        "Use an existing noninteractive SSH login for each camera PC and the Create 2 computer. "
        "On Ubuntu, use local for hardware on the master. Put ssh_host under stations.a/b/c and mobile "
        "in my_course.yaml to avoid repeating host options. Optional ros_setup lists extra ROS setup.bash files."))
    parser.add_argument("--project", type=Path, default=default, help="Lab 7 project directory")
    profiles = parser.add_mutually_exclusive_group()
    profiles.add_argument("--race", dest="course_name", action="store_const", const="race_profile.yaml", help="use the original race profile")
    profiles.add_argument("--race-v2", dest="course_name", action="store_const", const="race_v2.yaml", help="use adaptive staging and clearance-checked diagonals")
    parser.set_defaults(course_name="my_route.yaml")
    parser.add_argument("--straight", action="store_true", help="base-only: steer away from side IR, track tags and stop before planned turns")
    parser.add_argument("--west",type=float,help="straight test only: surveyed west cross-aisle length in metres, both directions")
    parser.add_argument("--from-tag",choices=("4","6"),help="start at the marked wait point facing the selected tag, base-only straight run")
    parser.add_argument("--base-only", action="store_true", help="drive the selected route, pause at A/B/C and finish with just the base worker")
    parser.add_argument("--record-tags", nargs="?", const="all", choices=("all", "a", "b", "c"),
                        help="record fixed table camera poses before the race, then exit without motion")
    for role in ROLES:
        parser.add_argument("--" + role, metavar="USER@HOST", help="Ubuntu computer login or local")
    parser.add_argument("--domain", type=int, default=int(os.environ.get("ROS_DOMAIN_ID", "0")), help="lab ROS_DOMAIN_ID")
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--plan", action="store_true", help="show endpoints and deployment size without connecting")
    modes.add_argument("--prepare", action="store_true", help="deploy, build and collect calibration without enabling motion")
    parser.add_argument("--ready-timeout", type=float, default=150, help="seconds to wait for all hardware inputs")
    parser.add_argument("--run-timeout", type=float, default=1800, help="seconds allowed after the start command")
    args = parser.parse_args(argv)
    if args.straight and not args.base_only:
        parser.error("--straight is for run_base_only.py only")
    if args.west is not None and not args.straight:
        parser.error("--west requires --straight")
    if args.from_tag and not args.straight:
        parser.error("--from-tag requires run_base_only.py --straight")
    if args.record_tags and (args.base_only or args.prepare):
        parser.error("--record-tags cannot be combined with --base-only or --prepare")
    if not 0 <= args.domain <= 232 or not all(math.isfinite(s) and s > 0 for s in (args.ready_timeout, args.run_timeout)):
        parser.error("Use a valid ROS domain (0..232) and positive finite timeouts")
    project = args.project.resolve()
    course_name = args.course_name
    began = time.monotonic()
    endpoints, members = project_inputs(project, args, course_name)
    if args.base_only:
        check_local_route(project, course_name, straight=args.straight,west=args.west,from_tag=args.from_tag)
    bundle = make_bundle(project, members, split=args.base_only,
                         straight_profile=course_name if args.straight else None,west=args.west,from_tag=args.from_tag)
    log(f"Course: {course_name}")
    if args.straight:
        log("STRAIGHT TEST: side IR steering, front protection, live tag tracking, no corner cuts.")
        if args.from_tag:
            log(f"RESUME: vehicle must be centred at the wait point facing Tag {args.from_tag}. A fresh sighting is required.")
    if args.record_tags:
        log("Recording table tags only. Keep each reference tag visible to both cameras. No arm or base startup.")
    if args.base_only:
        log("Base-only route test. The only worker is the mobile base.")
    for role, ep in endpoints.items():
        log(f"{role}: {ep[0]}")
    if args.plan:
        size=sum(map(len,bundle)) if isinstance(bundle,tuple) else len(bundle)
        log(f"Local plan ({size} bytes); no SSH connections opened.")
        return 0
    run = uuid.uuid4().hex
    output = project / "runs" / "one_click" / run
    output.mkdir(parents=True, exist_ok=False)
    log(f"Local records: {output}")
    if args.record_tags:
        prepare(endpoints, bundle, run, args.domain, output, course_name, record_path=args.table_memory_path)
        return 0
    caches = prepare(endpoints, bundle, run, args.domain, output, course_name, base_only=args.base_only,
                     start_after=not args.prepare)
    if args.prepare:
        log("Preparation complete. No hardware was started.")
        return 0
    if args.base_only:
        log(f"base: deployment took {time.monotonic()-began:.1f}s. Starting ROS and waiting for readiness ...")
        latest = project / "runs" / "last_base.log"
        link = latest.with_name("latest-" + run)
        try:
            link.symlink_to(Path("one_click") / run / "session.log")
            link.replace(latest)
            link.symlink_to(Path("one_click") / run,target_is_directory=True)
            link.replace(latest.with_name("last_base"))
            log(f"base: live trace {latest}")
        except OSError:
            log(f"base: live trace {output / 'session.log'}")
    commands = {r: worker_command(ep, caches[r], "__agent", r, run, args.domain, course_name, base_only=args.base_only)
                for r, ep in endpoints.items()}
    supervise(commands, output, args.ready_timeout, args.run_timeout)
    return 0


def cli(argv=None):
    try:
        return main(argv)
    except KeyboardInterrupt:
        log("Interrupted. See the session log for stop confirmations.")
        return 130
    except Exception as error:
        log("Lab 7: " + str(error))
        return 1


if __name__ == "__main__":
    sys.exit(cli())
