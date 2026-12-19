#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "$0")/common.sh"
exec ros2 launch "$stage7c_dir/launch/stage7c.launch.py" "$@"
