#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "$0")/common.sh"
exec ros2 launch "$stage8e_dir/launch/stage8e.launch.py" "$@"
