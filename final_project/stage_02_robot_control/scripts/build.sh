#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
mkdir -p "$stage2_build_root" "$stage2_dir/artifacts"
colcon --log-base "$stage2_build_root/log" build \
  --base-paths "$stage2_dir/ros2_ws/src" \
  --build-base "$stage2_build_root/build" --install-base "$stage2_build_root/install" \
  --event-handlers console_direct+ 2>&1 | tee "$stage2_dir/artifacts/build.log"
