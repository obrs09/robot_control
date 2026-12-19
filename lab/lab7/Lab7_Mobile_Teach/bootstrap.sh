#!/usr/bin/env bash
set -eo pipefail
umask 077
exec 9>"$HOME/lab7_mobile/base.lock"
flock -n 9 || { echo 'Another Lab7 Mobile process owns the robot'; exit 2; }
source /opt/ros/humble/setup.bash
source "$1"
export PYTHONDONTWRITEBYTECODE=1 OPENCV_FOR_THREADS_NUM=1
export ROS_DOMAIN_ID="$(/usr/bin/python3 -c "import json; print(int(json.load(open('config/hardware.json'))['domain']))")"
export ROS_LOCALHOST_ONLY=0
if ! /usr/bin/python3 -c 'from create_msgs.msg import Bumper; assert hasattr(Bumper(),"light_signal_right")' 2>/dev/null; then
    colcon build --base-paths vendor/create_msgs --packages-select create_msgs > messages-build.log 2>&1 || { tail -40 messages-build.log; exit 1; }
    source install/local_setup.bash
fi
exec /usr/bin/python3 -u robot.py "$2"
