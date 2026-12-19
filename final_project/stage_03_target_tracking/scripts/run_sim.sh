#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
gui=true
rviz=true
for arg in "$@"; do
  case "$arg" in
    gui:=*) gui="${arg#gui:=}" ;;
    rviz:=*) rviz="${arg#rviz:=}" ;;
  esac
done
if [ -d /mnt/wslg ] && [ "${LIGHTING_GUI_MODE:-compat}" != native ] && { [ "${gui,,}" = true ] || [ "${rviz,,}" = true ]; }; then
  export LIGHTING_GUI_LOG_DIR="$stage3_dir/artifacts/gui_sessions"
  exec /usr/bin/python3 "$stage3_dir/../environment_setup/run_gui_desktop.py" ros2 launch lighting_tracking_bringup stage3.launch.py "$@"
fi
exec ros2 launch lighting_tracking_bringup stage3.launch.py "$@"

