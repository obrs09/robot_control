#!/usr/bin/env bash
set -eo pipefail
root=/mnt/e/e/7730/final_project/stage_04_orbit_and_aim
source "$root/scripts/common.sh"
colcon --log-base "$stage4_build_root/log" build --base-paths "$root/ros2_ws/src" \
  --build-base "$stage4_build_root/build" --install-base "$stage4_build_root/install" \
  --packages-select lighting_mast_manager lighting_aim_bringup > "$root/artifacts/lift_resume_build.log" 2>&1
bash "$root/scripts/test.sh"
cp "$root/artifacts/acceptance_results.json" "$root/artifacts/headless_results.json"
cp "$root/artifacts/motion_samples.json" "$root/artifacts/headless_motion_samples.json"
cp "$root/artifacts/state_events.json" "$root/artifacts/headless_state_events.json"
cp "$root/artifacts/acceptance.log" "$root/artifacts/headless_acceptance.log"
LIGHTING_ACCEPTANCE_GUI=1 bash "$root/scripts/test.sh"
cp "$root/artifacts/acceptance_results.json" "$root/artifacts/gui_results.json"
cp "$root/artifacts/motion_samples.json" "$root/artifacts/gui_motion_samples.json"
cp "$root/artifacts/state_events.json" "$root/artifacts/gui_state_events.json"
cp "$root/artifacts/acceptance.log" "$root/artifacts/gui_acceptance.log"
