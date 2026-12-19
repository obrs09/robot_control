#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "$0")/common.sh"
exec ros2 launch "$stage7b_dir/launch/stage7b.launch.py" "$@"
