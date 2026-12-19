# Lab 5 — AprilTag 1 and 2 size correction

Tags shown in the user's photos are `tag36h11`, IDs **1** and **2**.
The confirmed tag detection-square edge length is **0.136 m** (136 mm), not the `200 mm` text printed on the sheets. The value in `config/lab5_apriltag_params.yaml` is now `size: 0.136`, `tag.ids: [1,2]`, `tag.frames: ['1','2']`, `tag.sizes: [0.136,0.136]`.

## Copy only the corrected configuration into an existing my_package installation

On the workstation, place this archive in `~/Downloads` and run:

```bash
cd ~/Desktop/student/src/my_package
unzip -o ~/Downloads/Lab5_Part2_136mm.zip -d /tmp
cp /tmp/Lab5_Part2_136mm/config/lab5_apriltag_params.yaml config/
cd ~/Desktop/student
source /opt/ros/humble/setup.bash
colcon build --packages-select my_package --symlink-install
source ~/Desktop/student/install/setup.bash
```

## Verify both tags are detected (stationary/no robot motion)

Start the calibrated camera publisher for the SAME robot-mounted camera and 1280x720 calibration, and ensure the camera image and camera_info have the same nonempty frame ID. If it is running already, don't start a second camera publisher.

Terminal 1 (only if camera publisher is not already running on the robot):
```bash
source /opt/ros/humble/setup.bash
ros2 run v4l2_camera v4l2_camera_node --ros-args \
  -p video_device:=/dev/video0 -p image_size:="[1280,720]" \
  -p pixel_format:="YUYV" -p camera_frame_id:=camera \
  -p camera_info_url:="file:///home/pi/robot_camera_calibration/robot_camera.yaml" \
  -r image_raw:=/camera/image_raw -r camera_info:=/camera/camera_info
```
`/dev/video0` and the Pi YAML path are EXAMPLES; determine current camera device and copy valid calibration first. If the camera is connected to the workstation, use the previously verified workstation `/dev/video4` command and `ost.yaml`.

Terminal 2 (workstation):
```bash
source /opt/ros/humble/setup.bash
ros2 run image_proc image_proc --ros-args \
  -r image:=/camera/image_raw -r camera_info:=/camera/camera_info \
  -r image_rect:=/camera/image_rect
```

Terminal 3 (workstation):
```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/student/install/setup.bash
ros2 run apriltag_ros apriltag_node --ros-args \
  --params-file ~/Desktop/student/src/my_package/config/lab5_apriltag_params.yaml \
  -r image_rect:=/camera/image_rect -r camera_info:=/camera/camera_info
```

Terminal 4 (workstation):
```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /detections --once
ros2 run tf2_ros tf2_echo camera 1
# Stop with Ctrl+C; then inspect tag 2:
ros2 run tf2_ros tf2_echo camera 2
```

Expected: AprilTag ID 1 when seeing the green-wall tag; AprilTag ID 2 when seeing the red-wall tag. The two markers might not be simultaneously visible. Stop existing apriltag_ros before starting another copy.

## Route requirements and safety

The route has 0.8m + right turn, 1.8m using tag1 + right turn, 2.8m using tag2 + right turn, 1.0m stop. Obstacle=100, vision=50, odom=10. The code deliberately uses `allow_motion:=false` by default. Changing the tag size does NOT provide a tag map or verify the camera-to-robot matrix. Both tag centers' **world X/Y/Z and orientation** are still needed, and the demo extrinsic must not be marked verified based on RViz axes alone. The video/photo cannot provide metric locations accurately enough. No autonomous motion until those values are surveyed and the pose estimator agrees with measured robot positions.
