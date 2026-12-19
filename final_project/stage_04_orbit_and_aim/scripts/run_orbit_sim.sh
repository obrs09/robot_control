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
  export LIGHTING_GUI_LOG_DIR="$stage4_dir/artifacts/orbit/gui_sessions"
  exec /usr/bin/python3 "$stage4_dir/../environment_setup/run_gui_desktop.py" ros2 launch lighting_orbit_bringup orbit.launch.py "$@"
fi
exec ros2 launch lighting_orbit_bringup orbit.launch.py "$@"
