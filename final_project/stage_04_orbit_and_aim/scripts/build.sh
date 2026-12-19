#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
mkdir -p "$stage4_build_root" "$stage4_dir/artifacts"
bash "$stage4_dir/../stage_03_target_tracking/scripts/build.sh" > "$stage4_dir/artifacts/previous_build.log" 2>&1
source "$stage3_build_root/install/setup.bash"
colcon --log-base "$stage4_build_root/log" build \
  --base-paths "$stage4_dir/ros2_ws/src" \
  --build-base "$stage4_build_root/build" --install-base "$stage4_build_root/install" \
  --event-handlers console_direct+ 2>&1 | tee "$stage4_dir/artifacts/build.log"

