#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
task_dir=/mnt/e/e/7730/final_project/environment_setup
if ! grep -Fq 'source /opt/ros/humble/setup.bash' "$HOME/.bashrc"; then
  cp -p "$HOME/.bashrc" "$HOME/.bashrc.before-ros-humble"
  printf '\n# ROS 2 Humble environment\nif [ -f /opt/ros/humble/setup.bash ]; then\n  source /opt/ros/humble/setup.bash\nfi\n' >> "$HOME/.bashrc"
fi
rosdep update --rosdistro humble > "$task_dir/logs/rosdep-update.log" 2>&1
printf 'ROS distribution: %s\n' "$ROS_DISTRO"
ros2 pkg prefix rviz2
ros2 pkg prefix ros_gz_bridge
ign gazebo --versions
colcon version-check --help >/dev/null
MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA glxinfo -B > "$task_dir/logs/graphics.log"
cat "$task_dir/logs/graphics.log"
