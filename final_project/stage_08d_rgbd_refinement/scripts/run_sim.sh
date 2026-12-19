#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "$0")/common.sh"
exec ros2 launch "$stage8d_dir/launch/stage8d.launch.py" "$@"
