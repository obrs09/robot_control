#!/usr/bin/env bash
stage3_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
stage3_build_root="${STAGE3_BUILD_ROOT:-$HOME/.cache/lighting_robot/stage_03}"
export PYTHONNOUSERSITE=1
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
export QT_QPA_PLATFORM=xcb
source "$stage3_dir/../stage_02_robot_control/scripts/common.sh"
if [ -f "$stage3_build_root/install/setup.bash" ]; then source "$stage3_build_root/install/setup.bash"; fi

