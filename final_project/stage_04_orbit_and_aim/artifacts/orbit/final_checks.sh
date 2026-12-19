#!/usr/bin/env bash
set -eo pipefail
source /mnt/e/e/7730/final_project/stage_04_orbit_and_aim/scripts/common.sh
colcon --log-base "$stage4_build_root/log" build --base-paths "$stage4_dir/ros2_ws/src" \
  --build-base "$stage4_build_root/build" --install-base "$stage4_build_root/install" \
  --packages-select lighting_orbit_control > "$stage4_dir/artifacts/orbit/cli_build.log" 2>&1
/usr/bin/python3 "$stage4_dir/tools/plot_orbit_results.py"
bash "$stage4_dir/scripts/test.sh" > "$stage4_dir/artifacts/orbit/stage4a_regression.log" 2>&1
cp "$stage4_dir/artifacts/acceptance_results.json" "$stage4_dir/artifacts/orbit/stage4a_regression.json"
tail -2 "$stage4_dir/artifacts/orbit/stage4a_regression.log"
