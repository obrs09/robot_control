#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
gui=false
rviz=false
for arg in "$@"; do
  case "$arg" in gui:=*) gui="${arg#gui:=}" ;; rviz:=*) rviz="${arg#rviz:=}" ;; esac
done
if [ -d /mnt/wslg ] && [ "${LIGHTING_GUI_MODE:-compat}" != native ] && { [ "${gui,,}" = true ] || [ "${rviz,,}" = true ]; }; then
  export LIGHTING_GUI_LOG_DIR="$stage6c_dir/artifacts/gui_sessions"
  exec /usr/bin/python3 -s "$stage6c_dir/../environment_setup/run_gui_desktop.py" ros2 launch "$stage6c_dir/launch/stage6c.launch.py" "$@"
fi
exec ros2 launch "$stage6c_dir/launch/stage6c.launch.py" "$@"
