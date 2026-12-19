#!/usr/bin/env bash
stage2_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
stage2_build_root="${STAGE2_BUILD_ROOT:-$HOME/.cache/lighting_robot/stage_02}"
source /opt/ros/humble/setup.bash
export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
export QT_QPA_PLATFORM=xcb
if [ -f "$stage2_build_root/install/setup.bash" ]; then source "$stage2_build_root/install/setup.bash"; fi
