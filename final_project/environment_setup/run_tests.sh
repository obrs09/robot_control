#!/usr/bin/env bash
set -eo pipefail
script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$script_dir/ros_env.sh"
export ROS_DOMAIN_ID=73 ROS_LOCALHOST_ONLY=1
export IGN_PARTITION=lighting_environment_test
# Humble apt packages use Ubuntu's Python 3.10, even when Conda is active.
/usr/bin/python3 "$script_dir/test_runtime.py" 2>&1 | tee "$script_dir/logs/runtime-tests.log"
