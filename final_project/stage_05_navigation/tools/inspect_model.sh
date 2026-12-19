#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/../scripts/common.sh"
xacro "$stage5_dir/../stage_02_robot_control/ros2_ws/src/lighting_description/urdf/robot.urdf.xacro" \
  sensor_extension:="$stage5_dir/ros2_ws/src/lighting_lidar/urdf/lidar.xacro" \
  > "$stage5_dir/artifacts/model.urdf"
ign sdf -p "$stage5_dir/artifacts/model.urdf" > "$stage5_dir/artifacts/model.sdf"
grep -n -B 5 -A 5 -E 'visibility|lidar_sensor' "$stage5_dir/artifacts/model.sdf"
