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
vision_ok() {
    local pair pkg exe f
    for pair in v4l2_camera/v4l2_camera_node image_proc/rectify_node apriltag_ros/apriltag_node; do
        pkg="${pair%/*}"
        exe="${pair#*/}"
        f="$(ros2 pkg prefix "$pkg")/lib/$pkg/$exe" || return 1
        [[ -x "$f" ]] || return 1
        if LC_ALL=C ldd "$f" | grep 'not found'; then return 1; fi
    done
}
if ! vision_ok; then
    source /etc/os-release
    [[ "$ID" == ubuntu && "$VERSION_CODENAME" == jammy && "$(uname -m)" == aarch64 ]] || { echo 'Missing ROS camera stack. Offline kit requires Ubuntu Jammy arm64'; exit 2; }
    (cd vendor/jammy-arm64 && sha256sum -c SHA256SUMS)
    for deb in vendor/jammy-arm64/*.deb; do dpkg-deb -x "$deb" vision; done
    ros="$PWD/vision/opt/ros/humble"
    export AMENT_PREFIX_PATH="$ros:${AMENT_PREFIX_PATH:-}"
    export LD_LIBRARY_PATH="$ros/lib:$ros/lib/aarch64-linux-gnu:$PWD/vision/usr/lib/aarch64-linux-gnu:${LD_LIBRARY_PATH:-}"
    export PYTHONPATH="$ros/local/lib/python3.10/dist-packages:$ros/lib/python3.10/site-packages:${PYTHONPATH:-}"
    vision_ok || { echo 'Camera dependency verification failed'; exit 2; }
fi
exec /usr/bin/python3 -u robot.py "${@:2}"
