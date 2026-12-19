#!/bin/sh
# Install on the project's Raspberry Pi 4B, with its working IMX708 and detector.
set -eu
source_dir=$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd -P)
app="$HOME/.local/share/lighting-console"
camera="$HOME/.local/share/roomba-camera"
camera_src="$source_dir/../camera_live"
if [ -d "$camera_src" ]; then
    mkdir -p "$camera"
    for file in preview.py latest_frame.py v4l2_frames.py gimbal_runtime.py gimbal_trial.py person_preview.py person_track.py face_detector.py pose_anchor.py index.html person.html movenet-lightning-int8.tflite; do
        if [ -f "$camera_src/$file" ] && [ ! "$camera_src/$file" -ef "$camera/$file" ]; then
            install -m 0644 "$camera_src/$file" "$camera/$file"
        fi
    done
    for file in face_detection_yunet_2022mar.onnx face_detection_yunet_2023mar.onnx LICENSE; do
        if [ -f "$camera_src/yunet/$file" ] && [ ! "$camera_src/yunet/$file" -ef "$camera/yunet/$file" ]; then
            install -D -m 0644 "$camera_src/yunet/$file" "$camera/yunet/$file"
        fi
    done
    if [ ! -e "$camera/gimbal-range.json" ] && [ -f "$camera_src/gimbal-range.json" ]; then
        install -m 0644 "$camera_src/gimbal-range.json" "$camera/gimbal-range.json"
    fi
fi
stage=stage_08a_person_detection
detector_src="$source_dir/../../$stage"
detector="$HOME/lighting_robot_pi/vision/$stage"
if [ -d "$detector_src" ]; then
    for file in lighting_person_detection/__init__.py lighting_person_detection/detector.py lighting_person_detection/detector_config.py config/detector.json config/weights.sha256 assets/weights/yolox_nano.onnx; do
        if [ -f "$detector_src/$file" ] && [ ! "$detector_src/$file" -ef "$detector/$file" ]; then
            install -D -m 0644 "$detector_src/$file" "$detector/$file"
        fi
    done
fi
mkdir -p "$app" "$HOME/.config/systemd/user"
geometry="$source_dir/../roomba675_kinematics/camera_to_head.py"
if [ ! -f "$geometry" ]; then geometry="$source_dir/camera_to_head.py"; fi
if [ -f "$geometry" ] && [ ! "$geometry" -ef "$app/camera_to_head.py" ]; then
    install -m 0644 "$geometry" "$app/camera_to_head.py"
fi
polar="$source_dir/../../stage_04_orbit_and_aim/ros2_ws/src/lighting_orbit_control/lighting_orbit_control/polar.py"
if [ ! -f "$polar" ]; then polar="$source_dir/arc_polar.py"; fi
if [ -f "$polar" ] && [ ! "$polar" -ef "$app/arc_polar.py" ]; then
    install -m 0644 "$polar" "$app/arc_polar.py"
fi
if [ "$source_dir" != "$app" ]; then
    for file in server.py control.py recording.py clean_button.py lamp_sync.py manual_arc.py arc_detour.py box_orbit.py run_box_orbit.py person_view.py person_follow.py box_follow.py output_worker.py devices.py roomba.py vision.py pair.py park.py test_controls.py; do
        install -m 0644 "$source_dir/$file" "$app/$file"
    done
    mkdir -p "$app/web" "$app/services"
    cp "$source_dir"/web/* "$app/web/"
    cp "$source_dir"/services/* "$app/services/"
    if [ -d "$source_dir/network" ]; then
        mkdir -p "$app/network"
        for file in install-wifi.py install_selector.py selector_service.py update-selector.py lighting-wifi lighting-wifi.service; do
            install -m 0644 "$source_dir/network/$file" "$app/network/$file"
        done
    fi
fi
export LD_LIBRARY_PATH="$app/deps/usr/lib/aarch64-linux-gnu"
export PYTHONPATH="$app/deps/usr/lib/python3/dist-packages"
if ! /usr/bin/python3 -c 'import lgpio' 2>/dev/null; then
    mkdir -p "$app/deps/packages"
    (cd "$app/deps/packages" && apt-get download python3-lgpio liblgpio1)
    for package in "$app"/deps/packages/*.deb; do dpkg-deb -x "$package" "$app/deps"; done
fi
sudo install -D -m 0755 "$app/services/setup-pwm" /usr/local/libexec/lighting-console-pwm
sudo install -m 0644 "$app/services/lighting-console-pwm.service" /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now lighting-console-pwm.service
sudo loginctl enable-linger "$(id -un)"
install -m 0644 "$app/services/lighting-console.service" "$HOME/.config/systemd/user/"
systemctl --user daemon-reload
systemctl --user enable lighting-console.service
systemctl --user restart lighting-console.service
systemctl --user is-active lighting-console.service
