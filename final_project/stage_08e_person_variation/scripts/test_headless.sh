#!/usr/bin/env bash
set -eo pipefail
export ROS_DOMAIN_ID="${STAGE8E_TEST_DOMAIN:-96}" IGN_PARTITION="lighting_8e_$(cat /proc/sys/kernel/random/uuid)"
export ROS_LOCALHOST_ONLY=1 LIBGL_ALWAYS_SOFTWARE=1
source "$(dirname -- "$0")/common.sh"
exec /usr/bin/python3 -s "$stage8e_dir/tests/run_matrix.py" "$@"
