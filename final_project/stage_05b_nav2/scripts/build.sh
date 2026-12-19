#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
mkdir -p "$stage5b_build_root" "$stage5b_dir/artifacts"
if [ "${STAGE5B_SKIP_PREVIOUS_BUILD:-0}" != 1 ]; then
  bash "$stage5b_dir/../stage_05_navigation/scripts/build.sh" > "$stage5b_dir/artifacts/previous_build.log" 2>&1
  source "$stage5_build_root/install/setup.bash"
fi
colcon --log-base "$stage5b_build_root/log" build --base-paths "$stage5b_dir/ros2_ws/src" --build-base "$stage5b_build_root/build" --install-base "$stage5b_build_root/install" > "$stage5b_dir/artifacts/build.log" 2>&1
tail -8 "$stage5b_dir/artifacts/build.log"
