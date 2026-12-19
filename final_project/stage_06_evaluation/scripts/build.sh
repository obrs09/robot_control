#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
# The evaluator is a separate Python module, not another robot controller.
# Only the reused ROS packages need a colcon build.
bash "$stage6_dir/../stage_05b_nav2/scripts/build.sh"
/usr/bin/python3 -s -m compileall -q "$stage6_dir/lighting_evaluation"
