#!/usr/bin/env bash
stage5_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
stage5_build_root="${STAGE5_BUILD_ROOT:-$HOME/.cache/lighting_robot/stage_05}"
source "$stage5_dir/../stage_04_orbit_and_aim/scripts/common.sh"
if [ -f "$stage5_build_root/install/setup.bash" ]; then source "$stage5_build_root/install/setup.bash"; fi
