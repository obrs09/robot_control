#!/usr/bin/env bash
set -eo pipefail
# Separate simultaneous tests by setting STAGE7A_TEST_DOMAIN to a different idle domain.
export ROS_DOMAIN_ID="${STAGE7A_TEST_DOMAIN:-89}" IGN_PARTITION="lighting_7a_test_$(cat /proc/sys/kernel/random/uuid)"
export ROS_LOCALHOST_ONLY=1 LIBGL_ALWAYS_SOFTWARE=1
source "$(dirname -- "$0")/common.sh"
exec /usr/bin/python3 -s "$stage7a_dir/tests/acceptance.py"
