#!/usr/bin/env bash
set -euo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ -e /tmp/.X11-unix/X77 ]]; then echo 'Display :77 is busy'; exit 1; fi
auth_file=$(mktemp /tmp/lighting_gui_auth.XXXXXX)
cookie=$(/usr/bin/python3 -c 'import secrets; print(secrets.token_hex(16))')
xauth -f "$auth_file" add :77 MIT-MAGIC-COOKIE-1 "$cookie"
xephyr_pid=''; wm_pid=''
cleanup() {
    [[ -z "$wm_pid" ]] || kill "$wm_pid" 2>/dev/null || true
    [[ -z "$xephyr_pid" ]] || kill "$xephyr_pid" 2>/dev/null || true
    rm -f -- "$auth_file"
}
trap cleanup EXIT
Xephyr :77 -screen 1600x900 -resizeable -no-host-grab -nolisten tcp -auth "$auth_file" >"$root/xephyr_probe.log" 2>&1 &
xephyr_pid=$!
export DISPLAY=:77 XAUTHORITY="$auth_file"
for attempt in {1..100}; do
    if xdpyinfo >/dev/null 2>&1; then break; fi
    kill -0 "$xephyr_pid" || exit 1
    sleep .1
done
xdpyinfo >/dev/null
openbox >"$root/openbox_probe.log" 2>&1 &
wm_pid=$!
export LIBGL_ALWAYS_SOFTWARE=1
set +u
source "$root/../scripts/common.sh"
set -u
/usr/bin/python3 "$root/gui_probe.py"
