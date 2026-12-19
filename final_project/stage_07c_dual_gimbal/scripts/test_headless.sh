#!/usr/bin/env bash
set -eo pipefail
export ROS_DOMAIN_ID="${STAGE7C_TEST_DOMAIN:-91}" IGN_PARTITION="lighting_7c_$(cat /proc/sys/kernel/random/uuid)"
export ROS_LOCALHOST_ONLY=1 LIBGL_ALWAYS_SOFTWARE=1
source "$(dirname -- "$0")/common.sh"
exec /usr/bin/python3 -s "$stage7c_dir/tests/acceptance.py" "$@"
