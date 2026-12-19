#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "$0")/common.sh"
exec ros2 launch "$stage8b_dir/launch/stage8b.launch.py" "$@"
