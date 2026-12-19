# Lab 5 Part 2 — ROS 2 Humble: A → B → C → D → E

## Exact path and route

This package builds on the uploaded **Lab 3** `dead_reckoning.py` feedback controller, **Lab 4** `vel_mux.py`, `obstacle_avoidance_light.py`, and `lab4_system.launch.py`. The original files stay unchanged; the Lab 5 nodes have new filenames, and `lab5_safe_mux.py` imports the original `vel_mux.py` class.

World frame `lab5_world` is initially aligned with the robot pose at A: forward +X, left +Y, counterclockwise +yaw.

| Leg | Position goal (m) | Turn *after* reaching position | Required tag |
| --- | --- | --- | --- |
| A→B | (0.8, 0.0) | right 90° → −90° | none |
| B→C | (0.8, −1.8) | right 90° → −180° | tag 1 |
| C→D | (−2.0, −1.8) | right 90° → +90° | tag 2 |
| D→E | (−2.0, −0.8) | stop | none |

**The tag is not a waypoint:** the camera uses its pose to correct the robot localization. The controller otherwise operates like Lab 3: `Twist` commands from position and angle errors. It uses the same Lab 3-style `T_error = inv(T_current) @ T_goal`, polar `rho/alpha/beta`, and feedback gains (K_rho, K_alpha, K_beta). At B/C/D it does a separate in-place right turn rather than moving and rotating at the same time.

## Architecture

```
robot-mounted camera → /camera/image_raw → image_proc → /camera/image_rect
           │                                     │
       /camera/camera_info                    apriltag_ros
                                                 │ /tf (camera → 1, camera → 2)
                                                 ▼
                  measured fixed world map + verified R_T_C
                               │
                         vision_pose_estimator
                               │
          /vision/tag1/pose       /vision/tag2/pose
                               │
/odom ────────────────── lab5_route_controller
                          │             │
            /feedback/cmd_vel  /vision_feedback/cmd_vel
                          │             │
/bumper → obstacle_avoidance_light → /obstacle_avoidance/cmd_vel
                          │             │             │
                          └─────────────┴─────────────┤
                                                lab5_safe_mux
                                                      │
                                                   /cmd_vel
                                                      │
                                                    robot
```

The multiplexer priorities are obstacle=100 > vision=50 > wheel odometry=10. The multiplexer is the only publisher to `/cmd_vel`. It requires a healthy `/obstacle_avoidance/ready` heartbeat. It publishes zero Twist until the safety verification flags AND launch motion enable are all true, and until it receives a fresh `/lab5/route_active` heartbeat. This also guarantees the robot stays stopped after reaching E, even if the obstacle avoidance node continues publishing.

`lab5_route_controller` decides which *pose* to use and publishes only one control source at a time. During the tagged legs it uses a **fresh camera-derived pose**; a lost tag switches to wheel odometry **anchored to the last accepted vision correction**. A missing required tag stops progression at C/D. The position goal still comes from the route in world coordinates, not an AprilTag pixel location.

## Must be measured before actual robot motion

1. Mount the **same physically calibrated camera** on the moving robot. Using a camera still sitting on the workstation is NOT robot-mounted vision.
2. Verify the **true** `^R T_C` (robot center to camera optical frame) using measured head-eye samples and the correct frame convention. The demo `R_T_C` previously visualized in RViz was averaged from nine simulated trials; it must NOT be accepted as verified geometry.
3. Measure **each** fixed AprilTag's world pose with respect to A (`lab5_world`): `[x,y,z,qx,qy,qz,qw]`. Measurements must describe the actual tag center and tag axis orientation, not just its printed ID or physical height. Neither tag pose was supplied, so YAML contains zero **placeholders**.
4. In the NEW `config/lab5_apriltag_params.yaml`, confirm family `36h11`, ids `[1,2]`, and the **actual physical tag edge lengths**. The file lists both IDs and uses the user-measured **0.136 m** tag edges. The tag center height 0.17 m is not the edge length. World tag center poses and orientations still must be measured.
5. Confirm `frame_id: camera` in `/camera/image_raw` and `/camera/camera_info`, and that the camera/AprilTag TF matches their orientation conventions. Both tag poses have to be known in the SAME world frame.
6. Verify `/odom` and `/bumper` on the workstation from the actual robot driver; check IR bumper flags and emergency stop. Clear the route and test with a human ready to stop the robot.

### Transform formula

`tf2_echo camera 1` gives `^C T_M` (marker in camera). For a known fixed tag `^O T_M` and verified camera mounting `^R T_C`:

```
^O T_R = (^O T_M) @ inv(^C T_M) @ inv(^R T_C)
```

`R_T_M @ T` from your previous notebook is kept as a historical RViz demonstration, **not** used by this navigation pose estimator for raw camera→tag TF. A matrix looking reasonable in RViz does not validate direction or marker-map orientation. The included `tests/test_lab5_math.py` independently checks the transform composition.

## Files and exact destination on workstation

Project root **`/home/student/Desktop/student/src/my_package`** (the ROS package):

| Supplied file | Destination relative to package root |
| --- | --- |
| `my_package/lab5_math.py` | `my_package/lab5_math.py` |
| `my_package/vision_pose_estimator.py` | `my_package/vision_pose_estimator.py` |
| `my_package/lab5_route_controller.py` | `my_package/lab5_route_controller.py` |
| `my_package/lab5_safe_mux.py` | `my_package/lab5_safe_mux.py` |
| `config/lab5_vision.yaml` | `config/lab5_vision.yaml` |
| `config/lab5_route.yaml` | `config/lab5_route.yaml` |
| `config/lab5_mux.yaml` | `config/lab5_mux.yaml` |
| `config/lab5_avoidance_light.yaml` | `config/lab5_avoidance_light.yaml` |
| `config/lab5_apriltag_params.yaml` | `config/lab5_apriltag_params.yaml` |
| `launch/lab5_part2.launch.py` | `launch/lab5_part2.launch.py` |

**Do not delete or replace** the existing `dead_reckoning.py`, `vel_mux.py`, `obstacle_avoidance_light.py`, `lab4_system.launch.py`, `setup.py`, or `apriltag_params.yaml`. The new code imports your existing `my_package.vel_mux` and runs your existing `obstacle_avoidance_light` executable. The old Lab 3 node has independent goals and must NOT run simultaneously with this Lab 5 controller. The original `calibrationdata/apriltag_params.yaml` remains untouched; this launch uses the new `config/lab5_apriltag_params.yaml` by default.

### Installing the downloaded ZIP

The commands below assume the ZIP is downloaded in `~/Downloads`:

```bash
cd ~/Desktop/student/src/my_package
mkdir -p my_package config launch
unzip ~/Downloads/Lab5_Part2_136mm.zip -d /tmp
cp /tmp/Lab5_Part2_136mm/my_package/*.py my_package/
cp /tmp/Lab5_Part2_136mm/config/*.yaml config/
cp /tmp/Lab5_Part2_136mm/launch/*.launch.py launch/
```

### Update `setup.py` *without removing existing Lab 3/4 entry points*

Open:

```bash
nano ~/Desktop/student/src/my_package/setup.py
```

Add these three lines to the existing `entry_points={'console_scripts': [...]}` list:

```python
'vision_pose_estimator = my_package.vision_pose_estimator:main',
'lab5_route_controller = my_package.lab5_route_controller:main',
'lab5_safe_mux = my_package.lab5_safe_mux:main',
```

Make sure the *existing* `data_files` list installs launch and config files. If not already present, ensure `setup.py` imports `os` and `glob` (`from glob import glob`), and add these entries to the current `data_files` list (do not create a second `data_files` keyword):

```python
(os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
(os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
```

Check `package.xml` lists ROS dependencies already required by the existing package, including `rclpy`, `geometry_msgs`, `nav_msgs`, `std_msgs`, `tf2_ros`, `create_msgs`; as needed add `<exec_depend>tf2_ros</exec_depend>` and `<exec_depend>nav_msgs</exec_depend>`.

### Build

```bash
cd ~/Desktop/student
source /opt/ros/humble/setup.bash
colcon build --packages-select my_package --symlink-install
source ~/Desktop/student/install/setup.bash
ros2 pkg executables my_package | grep -E 'vision_pose_estimator|lab5_route_controller|lab5_safe_mux|vel_mux|obstacle_avoidance_light'
```

### Local math tests (no real robot required)

With the ZIP extracted:

```bash
cd /tmp/Lab5_Part2_ROS2_Files
python3 -m unittest discover -s tests -v
```

## Running all nodes — terminals

**First: stop any Lab 3 / Lab 4 launches or publishers to `/cmd_vel`.** There must be only ONE final `/cmd_vel` publisher, `vel_mux`.

**Terminal 1 — Raspberry Pi SSH: robot driver + camera**

```bash
ssh pi@198.51.100.26
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
ros2 topic list | grep -E '^/odom$|^/bumper$'
```

If `/odom` or `/bumper` are missing, run the SAME hardware driver command from your previous Lab 4 robot setup. That command was not included in the supplied files; we cannot safely invent its package/executable. If the robot-mounted camera is on the Pi, ensure the YAML is actually copied to the Pi, then (with device path confirmed and supported format checked):

```bash
ros2 run v4l2_camera v4l2_camera_node \
  --ros-args -p video_device:=/dev/video0 \
  -p image_size:="[1280,720]" -p pixel_format:="YUYV" \
  -p frame_rate:=30.0 -p camera_frame_id:=camera \
  -p camera_info_url:="file:///home/pi/robot_camera_calibration/robot_camera.yaml" \
  -r image_raw:=/camera/image_raw -r camera_info:=/camera/camera_info
```

This camera command requires a **second Pi SSH terminal** if the robot driver is running in the first one. If Pi camera device numbers change, use `v4l2-ctl --list-devices`.

**Terminal 2 — workstation: launch perception + navigation stack in DRY RUN**

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/student/install/setup.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
ros2 launch my_package lab5_part2.launch.py \
  start_camera:=false start_perception:=true allow_motion:=false
```

That assumes robot-mounted camera ROS topics arrive from the Pi and no `image_proc` or `apriltag_node` is running separately. If they are already running, launch with `start_perception:=false` instead. **If the robot-mounted camera really is directly connected to this workstation**, optionally use:

```bash
ros2 launch my_package lab5_part2.launch.py \
  start_camera:=true start_perception:=true allow_motion:=false \
  camera_device:=/dev/video4
```

**Terminal 3 — verify topics and inspect state**

```bash
source /opt/ros/humble/setup.bash
source ~/Desktop/student/install/setup.bash
ros2 topic list | grep -E 'camera|tf|vision|odom|bumper|lab5|cmd_vel'
ros2 topic echo /lab5/route_state --once
ros2 topic echo /lab5/pose_source --once
ros2 topic echo /lab5/expected_tag_id --once
ros2 topic echo /lab5/debug_cmd_vel --once
ros2 topic info /cmd_vel -v
```

Expected in dry run: no commanded motion; `/lab5/debug_cmd_vel` reports the computed Twist, and `/cmd_vel` is published as zero by `lab5_safe_mux`. With unverified tag map, `/vision/tag1/pose` and `/vision/tag2/pose` will NOT be published. This is intentional.

**Terminal 4 — TF and AprilTag detection**

```bash
ros2 topic echo /detections --once
ros2 run tf2_ros tf2_echo camera 1
# On the C→D leg, instead check:
ros2 run tf2_ros tf2_echo camera 2
```

If tag 2 is not detected, check the NEW `config/lab5_apriltag_params.yaml` for both IDs, their correctly measured edge sizes, and a matching family, then restart the detector.

**Terminal 5 — RViz2 debug visualization**

```bash
rviz2
```

Use `Fixed Frame = lab5_world`, add **Path** topic `/lab5/trajectory`, **Pose** topic `/lab5/current_pose`, **Pose** topic `/lab5/goal_pose`; show **TF** with `Fixed Frame = camera` when verifying live tag axes. A static publisher for demo frames `robot_avg_demo` and `camera_avg_demo` does not validate the live map pose and is not used by these nodes.

### Enabling actual robot motion only after verification

1. Enter measured tag world poses and REAL verified `robot_camera_pose` in `config/lab5_vision.yaml`, then set `camera_extrinsic_verified: true`, `tag_map_verified: true`.
2. In `config/lab5_route.yaml` set `geometry_verified: true` and `tag_map_verified: true`.
3. In `config/lab5_mux.yaml` set `geometry_verified: true` and `tag_map_verified: true`.
4. Rebuild or re-source if `--symlink-install` paths require it. Check the live vision poses against tape measurements at B→C and C→D with the robot stationary; confirm yaw, camera axis orientation, /bumper heartbeat, and a single `/cmd_vel` publisher.
5. Restart the navigation launch with `allow_motion:=true`. Use slower speed parameters and keep a physical emergency stop available for first trials.

```bash
ros2 launch my_package lab5_part2.launch.py \
  start_camera:=false start_perception:=true allow_motion:=true
```

The controller halts at C if no valid tag 1 was observed, and at D if no valid tag 2 was observed; it also stops on stale /odom or missing avoidance heartbeat. Vision localization rejects large position/yaw jumps rather than instantly driving toward an untrusted pose.

### Debugging

- `/lab5/route_state`: next goal, DRIVE/TURN/COMPLETE.
- `/lab5/route_active`: motion-authority heartbeat; false on E, stale odom, missing required tag, or dry run.
- `/lab5/pose_source`: ODOM, VISION, or WAIT.
- `/lab5/expected_tag_id`: -1 (A→B or D→E), 1 (B→C), 2 (C→D).
- `/lab5/current_pose`: the pose actually used for feedback control in `lab5_world`.
- `/lab5/goal_pose`: target goal in same world frame.
- `/lab5/trajectory`: the vision-corrected path for RViz2.
- `/vision/tag1/pose`, `/vision/tag2/pose`: world-frame robot pose computed from live AprilTag TF.
- `/feedback/cmd_vel`: wheel-odom fallback controller output.
- `/vision_feedback/cmd_vel`: vision-based controller output while tag fresh.
- `/obstacle_avoidance/cmd_vel`: IR avoidance commands.
- `/cmd_vel`: only the safe mux output.

This code has been syntax-checked and its frame-transform math has offline passing tests. It has **not** been run on your actual Create 2 robot or against your unprovided AprilTag map. It will need live camera/robot integration checks before you can treat the navigation as verified.
