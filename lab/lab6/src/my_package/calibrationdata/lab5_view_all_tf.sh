#!/usr/bin/env bash
# Lab 5 RViz2 visualization only: fixed snapshots from the uploaded files.
# This does NOT publish /cmd_vel and does NOT verify the camera extrinsic.
set -e
source /opt/ros/humble/setup.bash
set -u -o pipefail
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"

pids=()
cleanup() {
  echo 'Stopping Lab 5 demonstration TF publishers...'
  for pid in "${pids[@]}"; do kill "$pid" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

# Calculated matrix from R_T_C_result.txt: lab5_robot_demo -> lab5_camera_demo
ros2 run tf2_ros static_transform_publisher \
  --x -0.043046 --y -0.009538 --z 0.183534 \
  --qx -0.526203 --qy 0.457327 --qz -0.476594 --qw 0.535557 \
  --frame-id lab5_robot_demo --child-frame-id lab5_camera_demo \
  --ros-args -r __node:=lab5_static_camera &
pids+=("$!")

# First camera -> AprilTag 1 observation in file 1m_0
ros2 run tf2_ros static_transform_publisher \
  --x 0.00953437262547715 --y 0.08354180872698566 --z 1.0426911153348088 \
  --qx -0.9977767793992057 --qy -0.004908758265058608 \
  --qz 0.06517116189739644 --qw 0.013043091695886501 \
  --frame-id lab5_camera_demo --child-frame-id lab5_tag1_sample1 \
  --ros-args -r __node:=lab5_static_sample1 &
pids+=("$!")

# Second camera -> AprilTag 1 observation in file 1m_0
ros2 run tf2_ros static_transform_publisher \
  --x 0.009538004321776712 --y 0.08353385408609604 --z 1.0430456195066773 \
  --qx -0.997840113449009 --qy -0.004956842832688171 \
  --qz 0.06391987504963917 --qw 0.014310390450279901 \
  --frame-id lab5_camera_demo --child-frame-id lab5_tag1_sample2 \
  --ros-args -r __node:=lab5_static_sample2 &
pids+=("$!")

echo
echo 'Lab 5 TF samples are being published. Open RViz2 in another terminal.'
echo 'RViz2 Fixed Frame: lab5_robot_demo'
echo 'RViz2 Add -> TF; turn on Show Axes / Show Names / Show Arrows.'
echo 'The AprilTag sample frames almost overlap (two readings of the same tag).'
echo 'Press Ctrl+C here to stop all three publishers.'
echo
wait
