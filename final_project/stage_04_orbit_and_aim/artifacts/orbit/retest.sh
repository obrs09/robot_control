#!/usr/bin/env bash
set -eo pipefail
source /mnt/e/e/7730/final_project/stage_04_orbit_and_aim/scripts/common.sh
colcon --log-base "$stage4_build_root/log" build --base-paths "$stage4_dir/ros2_ws/src" \
  --build-base "$stage4_build_root/build" --install-base "$stage4_build_root/install" \
  --packages-select lighting_orbit_control lighting_orbit_bringup > "$stage4_dir/artifacts/orbit/rebuild.log" 2>&1
bash "$stage4_dir/scripts/test_orbit.sh"
