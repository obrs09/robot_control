#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
mkdir -p "$stage3_build_root" "$stage3_dir/artifacts"
# Regenerate exact marker geometry and matching PNG from the shared settings.
/usr/bin/python3 "$stage3_dir/tools/generate_tag_assets.py"
bash "$stage3_dir/../stage_02_robot_control/scripts/build.sh" > "$stage3_dir/artifacts/stage2_build.log" 2>&1
source "$stage2_build_root/install/setup.bash"
colcon --log-base "$stage3_build_root/log" build \
  --base-paths "$stage3_dir/ros2_ws/src" \
  --build-base "$stage3_build_root/build" --install-base "$stage3_build_root/install" \
  --event-handlers console_direct+ 2>&1 | tee "$stage3_dir/artifacts/build.log"

