#!/usr/bin/env bash
stage4_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
stage4_build_root="${STAGE4_BUILD_ROOT:-$HOME/.cache/lighting_robot/stage_04}"
source "$stage4_dir/../stage_03_target_tracking/scripts/common.sh"
if [ -f "$stage4_build_root/install/setup.bash" ]; then source "$stage4_build_root/install/setup.bash"; fi

