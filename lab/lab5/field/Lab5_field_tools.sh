# Source in Bash on the Create 2 robot. ROS data and run files stay on this machine.

_lab5_local_ros() {
  export ROS_DOMAIN_ID="$1" ROS_LOCALHOST_ONLY=1
  unset ROS_DISCOVERY_SERVER FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE CYCLONEDDS_URI
}

_lab5_use_bot_runtime() {
  local basedir="$1" ros="$1/opt/ros/humble"
  [[ -d "$basedir" ]] || return 0
  export PATH="$basedir/usr/bin:$PATH"
  export AMENT_PREFIX_PATH="$ros${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
  export LD_LIBRARY_PATH="$ros/lib:$ros/lib/aarch64-linux-gnu:$basedir/usr/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  export PYTHONPATH="$ros/local/lib/python3.10/dist-packages:$ros/lib/python3.10/site-packages${PYTHONPATH:+:$PYTHONPATH}"
}

_lab5_source_package() {
  if [[ -f "$WS/install/setup.bash" ]]; then
    source "$WS/install/setup.bash"
  else
    local prefix="$WS/install/my_package"
    [[ -f "$prefix/share/ament_index/resource_index/packages/my_package" ]] || return 1
    export AMENT_PREFIX_PATH="$prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
    export PYTHONPATH="$prefix/lib/python3.10/site-packages${PYTHONPATH:+:$PYTHONPATH}"
  fi
}

setup_lab5() {
  local kit session_env installed domain="${1:-66}" runtime package
  if [[ ! "$domain" =~ ^(0|[1-9][0-9]{0,2})$ ]] || (( domain > 232 )); then
    echo 'Use a ROS domain number from 0 through 232, for example: setup_lab5 66'
    return 1
  fi
  kit=$(dirname "$(realpath "${BASH_SOURCE[0]}")") || return 1
  if [[ -r "$HOME/.lab5_bot_maze.env" ]] &&
     (source "$HOME/.lab5_bot_maze.env" && tmux -L lab5-maze has-session -t '=lab5bot') 2>/dev/null; then
    echo 'An onboard console is already open. To return: source ~/.lab5_bot_maze.env && open_maze_console'
    return 1
  fi
  _lab5_local_ros "$domain"
  source /opt/ros/humble/setup.bash || return 1
  if [[ -f "$HOME/create_ws/install/setup.bash" ]]; then source "$HOME/create_ws/install/setup.bash" || return 1; fi
  _lab5_local_ros "$domain"
  python3 -c 'import numpy, yaml; from create_msgs.msg import Bumper; from ros2launch.api import get_share_file_path_from_package as locate; locate(package_name="create_bringup", file_name="create_2.launch")' || {
    echo 'Use the course bot with ROS Humble and the Create 2 driver. Load its course workspace, then rerun setup_lab5.'
    return 1
  }
  mkdir -p "$HOME/lab5_runs" "$HOME/lab5_field_ws" || return 1
  LAB=$(mktemp -d "$HOME/lab5_runs/maze_bot_$(date +%Y%m%d_%H%M%S)_XXXXXX") || return 1
  WS="$HOME/lab5_field_ws/${LAB##*/}"
  mkdir -p "$WS/src" "$LAB/inputs" "$LAB/checks" "$LAB/ros_logs" "$LAB/tag_turn" || return 1
  cp -a "$kit/src/my_package" "$WS/src/" || return 1
  cp "$kit/Lab5_field_tools.sh" "$kit/lab5_check_vision.py" "$kit/camera_handoff.yaml" "$LAB/inputs/" || return 1
  runtime="$WS/bot-runtime"
  if ! python3 "$kit/lab5_bot_deps.py"; then
    if [[ "$(dpkg --print-architecture)" != arm64 || ! -d "$kit/offline/jammy-arm64" ]] ||
       ! (. /etc/os-release && [[ "$ID" == ubuntu && "$VERSION_CODENAME" == jammy ]]); then
      echo 'The bundled runtime is for the Ubuntu 22.04 arm64 bot. Check the missing programs printed above.'
      return 1
    fi
    echo 'Loading the bundled ARM64 runtime in the separate maze workspace.'
    mkdir -p "$runtime" || return 1
    for package in "$kit"/offline/jammy-arm64/*.deb; do
      [[ -f "$package" ]] && dpkg-deb -x "$package" "$runtime" || return 1
    done
    _lab5_use_bot_runtime "$runtime"
    python3 "$kit/lab5_bot_deps.py" || return 1
  fi
  if command -v colcon >/dev/null; then
    (cd "$WS" && colcon build --executor sequential --base-paths src --packages-select my_package --symlink-install) || return 1
  else
    echo 'Installing the Python maze package directly in its private workspace.'
    (cd "$WS/src/my_package" && python3 setup.py install --prefix "$WS/install/my_package" \
       --install-lib "$WS/install/my_package/lib/python3.10/site-packages" \
       --install-scripts "$WS/install/my_package/lib/my_package" \
       --single-version-externally-managed --record "$WS/installed-files.txt") || return 1
  fi
  _lab5_source_package || return 1
  installed=$(ros2 pkg prefix my_package) || return 1
  [[ "$installed" == "$WS/install/my_package" ]] || { echo "ROS selected $installed instead of $WS/install/my_package."; return 1; }
  session_env="$LAB/field.env"
  {
    printf 'export LAB=%q WS=%q\n' "$LAB" "$WS"
    printf '%s\n' 'source "$LAB/inputs/Lab5_field_tools.sh"'
    printf '_lab5_local_ros %q\n' "$domain"
    printf '%s\n' 'source /opt/ros/humble/setup.bash' 'if [[ -f "$HOME/create_ws/install/setup.bash" ]]; then source "$HOME/create_ws/install/setup.bash"; fi'
    printf '%s\n' '_lab5_source_package' '_lab5_use_bot_runtime "$WS/bot-runtime"'
    printf '_lab5_local_ros %q\n' "$domain"
    printf '%s\n' 'export PKG="$WS/src/my_package" ROS_LOG_DIR="$LAB/ros_logs"'
  } > "$session_env" || return 1
  ln -sfn "$session_env" "$HOME/.lab5_bot_maze.env" || return 1
  source "$session_env" || return 1
  printf 'BOT READY  domain=%s  localhost=%s  data=%s\n' "$ROS_DOMAIN_ID" "$ROS_LOCALHOST_ONLY" "$LAB"
}

open_maze_console() {
  if [[ -n "${TMUX:-}" ]]; then echo 'Open this console from a normal bot shell outside tmux.'; return 1; fi
  tmux -L lab5-maze -f /dev/null new-session -A -s lab5bot -n drive -c "$LAB" bash --rcfile "$LAB/field.env" -i
}

_lab5_camera_device() {
  local dev name choice i
  local -a candidates=()
  for dev in /dev/video*; do
    [[ -c "$dev" ]] || continue
    if v4l2-ctl -d "$dev" --list-formats-ext 2>/dev/null | awk '
      /^[[:space:]]*\[[0-9]+\]:/ { yuyv = ($0 ~ /YUYV/) }
      yuyv && /Size: Discrete 1280x720([[:space:]]|$)/ { found = 1 }
      END { exit !found }'; then
      candidates+=("$dev")
    fi
  done
  if (( ${#candidates[@]} == 0 )); then
    echo 'No USB camera offers YUYV at 1280x720. Check its plug and run start_maze_sensors again.' >&2
    v4l2-ctl --list-devices >&2
    return 1
  fi
  if (( ${#candidates[@]} == 1 )); then printf '%s\n' "${candidates[0]}"; return; fi
  for i in "${!candidates[@]}"; do
    dev=${candidates[i]}; name=$(cat "/sys/class/video4linux/${dev##*/}/name" 2>/dev/null)
    printf '%s) %s %s\n' "$((i+1))" "$dev" "$name" >&2
  done
  read -r -p 'Number of the robot-mounted USB camera: ' choice </dev/tty || return 1
  [[ "$choice" =~ ^[1-9][0-9]*$ ]] && (( choice <= ${#candidates[@]} )) || return 1
  printf '%s\n' "${candidates[choice-1]}"
}

_lab5_sensor_window() {
  tmux -L lab5-maze list-windows -t '=lab5bot' -F '#{window_name}' 2>/dev/null | grep -Fxq sensors
}

start_maze_sensors() {
  local dev log
  if ! tmux -L lab5-maze has-session -t '=lab5bot' 2>/dev/null; then echo 'Run open_maze_console first.'; return 1; fi
  if _lab5_sensor_window; then echo 'The sensors window is already open.'; return 0; fi
  dev=$(_lab5_camera_device) || return 1
  log=$(mktemp "$LAB/checks/sensors_XXXXXX.txt") || return 1
  tmux -L lab5-maze new-window -d -t 'lab5bot:' -n sensors -c "$LAB" bash -c '
    source "$1" || exit 1
    set -o pipefail
    ros2 launch my_package lab5_bot_sensors.launch.py video_device:="$2" camera_info_url:="file://$LAB/inputs/camera_handoff.yaml" 2>&1 | tee -i "$3"
  ' bash "$LAB/field.env" "$dev" "$log" || return 1
  printf 'Starting base, camera %s and AprilTag on this bot. Console log: %s\n' "$dev" "$log"
}

stop_maze_sensors() {
  _lab5_sensor_window || { echo 'The sensors window is already closed.'; return 0; }
  tmux -L lab5-maze send-keys -t 'lab5bot:sensors' C-c || return 1
  local tick
  for ((tick=0; tick<60; tick++)); do
    if ! _lab5_sensor_window; then echo 'Sensors stopped.'; return 0; fi
    sleep .25
  done
  echo 'The sensors window is still open. Inspect it before starting a second driver.'
  return 1
}

maze_check() (
  local tag="${1:-3}" log
  [[ "$tag" =~ ^[123]$ ]] || { echo 'Use maze_check 1, 2 or 3.'; return 1; }
  log=$(mktemp -d "$LAB/checks/test_tag${tag}_XXXXXX") || return 1
  set -o pipefail
  {
    echo "Bot $(hostname), ROS domain $ROS_DOMAIN_ID, localhost $ROS_LOCALHOST_ONLY."
    timeout 10 ros2 param get /apriltag tag.ids || return 1
    check_camera_info || return 1
    echo 'Odometry:'
    timeout 10 ros2 topic echo /odom nav_msgs/msg/Odometry --qos-reliability best_effort --field header --once || return 1
    echo 'Bumper:'
    timeout 10 ros2 topic echo /bumper create_msgs/msg/Bumper --qos-reliability best_effort --field header --once || return 1
    python3 "$LAB/inputs/lab5_check_vision.py" --stage tag --tag "$tag" --check-stream
  } 2>&1 | tee "$log/preflight.txt"
)

run_maze() {
  local method="${1:-}" status
  [[ "$method" == classic || "$method" == joint ]] || { echo 'Use run_maze classic or run_maze joint, followed by ROS launch arguments.'; return 1; }
  shift
  if flock -n -E 75 "$HOME/lab5_runs/.onboard_drive.lock" ros2 launch my_package lab5_tag_turn.launch.py \
       method:="$method" allow_motion:=true output_dir:="$LAB/tag_turn" "$@"; then
    return 0
  else
    status=$?
    if (( status == 75 )); then echo 'Another maze drive is already running on this bot.'; fi
    return "$status"
  fi
}

show_maze_results() {
  python3 - "$LAB/tag_turn" <<'PY'
import json
import sys
from pathlib import Path
import yaml

summaries = sorted(Path(sys.argv[1]).glob('*/summary.json'))
if not summaries:
    print("No finished drive in", sys.argv[1])
for file in summaries:
    folder = file.parent
    result = json.loads(file.read_text())
    params = json.loads((folder/'run.json').read_text())['parameters']
    trigger = result.get('trigger') or {}
    print(f"\n{folder.name}  {result['status']}  method={params['method']}  target={params['target_tag']}")
    print("route_complete =", result['route_complete'], "  mapped =", result['observed_ids'], "  unseen =", result['unseen_ids'])
    print("trigger ID =", trigger.get('tag_id'), "  forward m =", trigger.get('forward_m'),
          "  turn degrees =", result['turn_deg'], "  after-turn m =", result['after_turn_progress_m'])
    tag_map = yaml.safe_load((folder/'tag_map.yaml').read_text())
    for tag in (1, 2, 3):
        name = f'O_T_M{tag}'
        pose = tag_map.get(name)
        print(name if pose is not None else name + " = null")
        if pose is not None:
            for row in pose:
                print("   " + " ".join(f"{value: .6f}" for value in row))
PY
}

pack_maze_results() {
  local folder="$HOME/Downloads" archive temporary
  local -a data=(tag_turn checks ros_logs inputs/camera_handoff.yaml)
  if [[ -s "$LAB/inputs/camera_info.txt" ]]; then data+=(inputs/camera_info.txt); fi
  mkdir -p "$folder" || return 1
  archive="$folder/Lab5_${LAB##*/}.tar.gz"
  temporary=$(mktemp "$folder/.lab5_bot_archive_XXXXXX") || return 1
  if tar -czf "$temporary" -C "$LAB" "${data[@]}" -C "$PKG/config" \
       lab5_apriltag_params.yaml lab5_tag_turn_calibrations.yaml lab5_avoidance_light.yaml &&
     tar -tzf "$temporary" >/dev/null && mv -f "$temporary" "$archive"; then
    ln -sfn "$archive" "$HOME/lab5_runs/latest_maze_results.tar.gz" || return 1
    printf 'Take this file home: %s\n' "$archive"
  else
    rm -f -- "$temporary"
    echo 'The archive could not be completed. The local run data are still in the session directory.'
    return 1
  fi
}

check_camera_info() {
  local sample
  sample=$(mktemp "$LAB/inputs/camera_info_XXXXXX") || return 1
  if ! timeout 12 ros2 topic echo /camera/camera_info --once --qos-reliability best_effort > "$sample"; then
    cp "$sample" "$LAB/inputs/camera_info.txt" || return 1
    echo 'No complete camera-info message. Check the Pi camera and ROS domain, then run check_camera_info again.'
    return 1
  fi
  cp "$sample" "$LAB/inputs/camera_info.txt" || return 1
  python3 - "$LAB/inputs/camera_handoff.yaml" "$sample" <<'PY'
import math, sys
from pathlib import Path
import yaml

expected_file, sample_file = map(Path, sys.argv[1:])
expected = yaml.safe_load(expected_file.read_text())
live = next((doc for doc in yaml.safe_load_all(sample_file.read_text()) if isinstance(doc, dict)), None)
if live is None:
    raise SystemExit(f"No CameraInfo in {sample_file}. Repeat the check.")
errors = []
for field, key in (("width", "image_width"), ("height", "image_height"), ("distortion_model", "distortion_model")):
    if live.get(field) != expected[key]:
        errors.append(f"{field}: got {live.get(field)}, expected {expected[key]}")
for field, key in (("k", "camera_matrix"), ("d", "distortion_coefficients"),
                   ("r", "rectification_matrix"), ("p", "projection_matrix")):
    entry = expected[key]
    target = entry["data"]
    if len(target) != entry["rows"] * entry["cols"]:
        raise SystemExit(f"Invalid {key} in {expected_file}. Extract the handoff kit again.")
    actual = live.get(field)
    if not isinstance(actual, list) or len(actual) != len(target):
        errors.append(f"{field.upper()}: expected {len(target)} numbers")
        continue
    for i, (got, want) in enumerate(zip(actual, target)):
        if not isinstance(got, (int, float)) or not math.isclose(got, want, rel_tol=0.0, abs_tol=1e-5):
            errors.append(f"{field.upper()}[{i}]: got {got}, expected {want}")
            break
if errors:
    print("MISMATCH:", " | ".join(errors))
    print("Message saved in", sample_file)
    raise SystemExit(1)
k = live["k"]
print(f"MATCH: {live['width']}x{live['height']}  fx={k[0]:.6f}  fy={k[4]:.6f}  cx={k[2]:.6f}  cy={k[5]:.6f}")
print("K, D, R and P match the handoff photo. CameraInfo saved in", sample_file.parent/"camera_info.txt")
PY
}
