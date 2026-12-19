#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "$0")/common.sh"
exec ros2 launch "$stage8c_dir/launch/stage8c.launch.py" "$@"
