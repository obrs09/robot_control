#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/../scripts/common.sh"
colcon --log-base "$stage5_build_root/log" build --base-paths "$stage5_dir/ros2_ws/src" \
  --build-base "$stage5_build_root/build" --install-base "$stage5_build_root/install" \
  > "$stage5_dir/artifacts/rebuild.log" 2>&1
bash "$stage5_dir/scripts/test.sh"
