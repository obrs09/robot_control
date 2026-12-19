#!/usr/bin/env bash
set -eo pipefail
export ROS_DOMAIN_ID="${STAGE8B_TEST_DOMAIN:-93}" IGN_PARTITION="lighting_8b_$(cat /proc/sys/kernel/random/uuid)"
export ROS_LOCALHOST_ONLY=1 LIBGL_ALWAYS_SOFTWARE=1
source "$(dirname -- "$0")/common.sh"
exec /usr/bin/python3 -s "$stage8b_dir/tests/verify.py" "$@"
