#!/usr/bin/env bash
stage5b_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
stage5b_build_root="${STAGE5B_BUILD_ROOT:-$HOME/.cache/lighting_robot/stage_05b}"
source "$stage5b_dir/../stage_05_navigation/scripts/common.sh"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
if [ -f "$stage5b_build_root/install/setup.bash" ]; then source "$stage5b_build_root/install/setup.bash"; fi
