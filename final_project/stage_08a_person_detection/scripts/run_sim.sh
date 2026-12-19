#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "$0")/common.sh"
exec ros2 launch "$stage8a_dir/launch/stage8a.launch.py" "$@"
