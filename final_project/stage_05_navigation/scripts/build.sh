#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
mkdir -p "$stage5_build_root" "$stage5_dir/artifacts"
bash "$stage5_dir/../stage_04_orbit_and_aim/scripts/build.sh" > "$stage5_dir/artifacts/previous_build.log" 2>&1
source "$stage4_build_root/install/setup.bash"
colcon --log-base "$stage5_build_root/log" build --base-paths "$stage5_dir/ros2_ws/src" \
  --build-base "$stage5_build_root/build" --install-base "$stage5_build_root/install" \
  > "$stage5_dir/artifacts/build.log" 2>&1
tail -8 "$stage5_dir/artifacts/build.log"
