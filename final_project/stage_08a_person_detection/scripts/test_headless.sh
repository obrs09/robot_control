#!/usr/bin/env bash
set -eo pipefail
export ROS_DOMAIN_ID="${STAGE8A_TEST_DOMAIN:-92}" IGN_PARTITION="lighting_8a_$(cat /proc/sys/kernel/random/uuid)"
export ROS_LOCALHOST_ONLY=1 LIBGL_ALWAYS_SOFTWARE=1
source "$(dirname -- "$0")/common.sh"
exec /usr/bin/python3 -s "$stage8a_dir/tests/experiment.py" "$@"
