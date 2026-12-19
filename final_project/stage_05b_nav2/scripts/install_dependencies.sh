#!/usr/bin/env bash
set -eo pipefail
source /etc/os-release
if [ "$ID" != ubuntu ] || [ "$VERSION_ID" != 22.04 ]; then
  echo 'This stage uses Ubuntu 22.04 and ROS 2 Humble.' >&2
  exit 1
fi
sudo apt-get update
sudo apt-get install -y ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-rmw-cyclonedds-cpp python3-numpy python3-scipy python3-matplotlib
