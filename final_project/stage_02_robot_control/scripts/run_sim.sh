#!/usr/bin/env bash
set -e
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
# WSLg on this machine hangs when the two native 3D windows are open together.
# Keep headless launches unchanged; place GUI launches in one local desktop.
gui=true
rviz=true
for argument in "$@"; do
  case "$argument" in
    gui:=*) gui=${argument#gui:=} ;;
    rviz:=*) rviz=${argument#rviz:=} ;;
  esac
done
if [[ -d /mnt/wslg && "${LIGHTING_GUI_MODE:-compat}" != native && ( "${gui,,}" == true || "${rviz,,}" == true ) ]]; then
  export LIGHTING_GUI_LOG_DIR="$stage2_dir/artifacts/gui_sessions"
  exec /usr/bin/python3 "$stage2_dir/../environment_setup/run_gui_desktop.py" \
    ros2 launch lighting_bringup stage2.launch.py "$@"
fi
exec ros2 launch lighting_bringup stage2.launch.py "$@"
