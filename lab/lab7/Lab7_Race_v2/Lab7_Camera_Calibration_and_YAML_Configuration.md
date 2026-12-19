# Lab 7 workstation camera calibration and YAML configuration

Work in the directory containing `run_lab7.py` on the Ubuntu master (for example, `~/Lab7_Race_v2`). **Change `my_course.yaml` when changing a camera or arm or reteaching a chute. Change `my_route.yaml` to adjust travel distances, turns, or station stops.** The [run guide](RACE_V2.md) gives the commands for a full collection attempt or a base-only test.

## Why there are two YAML files

| File | Controls | Change when |
|---|---|---|
| `my_course.yaml` | Map, three arm IPs, camera file paths, transforms, vacuum actions, stack points, and chutes | The site or hardware layout changes |
| `my_route.yaml` | Ordered driving commands and AprilTags used to calibrate the mobile base | The route, landmarks, or stop order changes |

The route loads `my_course.yaml`, whose `field_geometry` points to `maze_model/map_geometry.yaml`. Keep the three files in this layout on the master. The one-click launcher copies them to the active workers. The default mobile localization mode is `odom_tags`. The route can override mobile parameters.

Values under `stations.a`, `stations.b` and `stations.c` override shared `arm_defaults`. A's Studio page opens at `198.51.100.23:18333`. Verify the controller address in Device Info and the camera PC login separately. The B and C sketch addresses still need identification. Follow the [connection steps](RACE_V2.md#identify-the-camera-computer-and-arm-controller) for each station.

## Where camera files go

### Reuse the Lab 2 desktop layout

When A, B, and C each have an Ubuntu computer, each can use the paths below. `~` means the home directory of **the user launching that station's ROS nodes**. There are six cameras in total; each needs its own monocular calibration. The filenames may be the same on A, B, and C.

| `my_course.yaml` field | Default | File looked up on the station computer |
|---|---|---|
| `left_yaml` | `auto` | `~/Desktop/calibration/left/left.yaml`, left intrinsics |
| `right_yaml` | `auto` | `~/Desktop/calibration/right/right.yaml`, right intrinsics |
| `left_tag_params` | `auto` | `~/Desktop/apriltag_left_params.yaml`, left table-tag detector configuration |
| `right_tag_params` | `auto` | `~/Desktop/apriltag_right_params.yaml`, right table-tag detector configuration |

**Intrinsics** use ROS monocular calibration YAML containing `camera_matrix`, `distortion_coefficients`, `rectification_matrix`, and `projection_matrix`. The current startup resolution is 1280 × 720. The last column of projection matrix `P` must be all zero; a projection matrix containing stereo-baseline translation is rejected. Replace each file with the calibration for that camera and resolution.

**When both sides are `auto`**, both desktop intrinsics are used if present. If only one exists, the program identifies the missing file. If neither exists, it loads the package's `ost_left.yaml` and `ost_right.yaml`, so a successful startup can still be using Lab 6 example intrinsics. See the checks below for the paths actually loaded.

**Table-tag detector files** are also looked up as a pair. If neither exists, the station's `tag_id` and `tag_size_m` are used. Existing Lab 2 detector files supply detector parameters and the size for the corresponding ID. To specify table tags centrally in `my_course.yaml`, set both `left_tag_params` and `right_tag_params` to `course`.

### Keep calibration files in the Lab 7 project

To deploy all six intrinsics with the project, put the actual calibration files at these paths. The program reads the paths specified in YAML.

| Station | Left camera | Right camera |
|---|---|---|
| A | `calibration/a/left.yaml` | `calibration/a/right.yaml` |
| B | `calibration/b/left.yaml` | `calibration/b/right.yaml` |
| C | `calibration/c/left.yaml` | `calibration/c/right.yaml` |

Paths are relative to the directory containing `my_course.yaml`. For example, in the suggested Ubuntu layout B's left camera file is `~/Lab7_Race_v2/calibration/b/left.yaml`. The launcher transfers referenced project-relative files.

The following example is for B. Merge these fields into the **existing** `stations.b`, retaining its IP, dock, and taught values. Configure A and C using their own directories. The example tag ID and size must match the actual printed tag at that station.

```yaml
stations:
  b:
    left_device: /dev/video0
    right_device: /dev/video2
    left_yaml: calibration/b/left.yaml
    right_yaml: calibration/b/right.yaml
    left_tag_params: course
    right_tag_params: course
    tag_id: 1
    tag_size_m: 0.136   # black square side length in meters
```

## Camera intrinsics, table tags, and route landmarks

| Object | Configuration | Meaning |
|---|---|---|
| Each workstation camera | Station's `left_yaml`, `right_yaml` in `my_course.yaml` | Separate imaging calibration for each lens. Check the file after replacing a lens or camera. |
| Fixed AprilTag on each station table | Station's `tag_id`, `tag_size_m`, `base_from_tag_xyz_m`, `base_from_tag_quat_xyzw` | The last two give the **table-tag frame pose in the station arm's base frame**, with translation in meters and quaternion `[qx, qy, qz, qw]`. Both cameras must see the same tag during recording or live initialization. |
| Fixed camera poses | `arm_defaults.table_tag_mode` or `stations.a.table_tag_mode` and equivalent B/C overrides | [Record before the race](RACE_V2.md#record-table-tags-before-the-race) with `python3 run_lab7.py --record-tags`. Use `auto` to reuse available poses, `saved` to require them or `live` for live table tags. Re-record after any camera or arm base movement. |
| AprilTags seen along the route | `my_course.yaml` → `mobile.tag_world_poses` | Six model estimates are loaded automatically. Replace an individual TF frame with a surveyed [x, y, z, qx, qy, qz, qw] in the start map. |
| Mobile-base camera | `my_course.yaml → mobile.base_from_camera, mobile.camera_yaml, mobile.video_device` | Enter the camera pose in the base frame, the intrinsic file and the USB device on the base worker. The default `camera_yaml: auto` selects the included `mobile_camera_lab5.yaml`. |

The chute and stack point may remain in the cameras' blind area. Workstation stereo finds cubes in the original pick area. In the original and v1 collection profiles, each station records all four layers and unloads from the top. In v2, station A can switch to loading while it is still staging. For base-only tests the three arm workstations stay idle. A cube slipping in a blind area will not be seen by the workstation cameras.

## Common `my_course.yaml` fields

Arm fields may be shared under `arm_defaults` or overridden per station under `stations.a/b/c`.

| Change | Fields | Guidance |
|---|---|---|
| Map, start, finish line | `maze_model/maze.yaml` | The geometry builder writes the bounds, wall faces, start and tape into `maze_model/map_geometry.yaml`. The final stop and its clearance past the tape are in `my_course.yaml`. |
| Dock positions and order | `stations.*.dock`, `visit_order`, `map.finish` | Automatic planning uses these poses. A handwritten route accumulates its distances and turns. Chute projections are fixed separately in the field model. |
| Arm and camera workstation connections | `stations.a.robot_ip` and `stations.a.ssh_host`, likewise for B/C | Use the arm controller IP for `robot_ip` and the camera PC's SSH login for `ssh_host`. |
| Stack position beside chute | `stage_at_start`, `stack_base_m`, `cube_height_m` | Set staging to `true`. Stack point is `[x, y, z]` meters in the arm base frame; XY is the stack center, **Z is the empty support surface height**. Measure one cube's thickness. |
| Vacuum release over chute | `chute_tcp_m` | Station arm's vacuum tool center point (TCP) `[x, y, z]` in meters at release. |
| Table grasp depth | `grasp_z_source`, `grasp_tcp_z_m`, `table_z_m`, `press_m`, `camera_z_bias_m` | Current `fixed` uses `grasp_tcp_z_m` directly; increase Z if descent is too deep. `cube_height` uses table height + cube height − press; `camera` uses visual Z + bias − press. |
| Placement and repick heights | `stack_release_gap_m`, `press_m` | Layer n top Z = empty support Z + n × cube height. Add the release gap for placement; subtract press when repicking. |
| Travel and observation | `travel_z_m`, `approach_dz_m`, `observation_tcp_m`, `tcp_rpy_rad`, `workspace_min_m`, `workspace_max_m` | Heights, approach, observation position, and workspace use meters; TCP RPY uses radians. |
| Speed and waits | `travel_speed_mm_s`, `descent_speed_mm_s`, `hold_s`, `gripper_settle_s` | Speeds are mm/s and times are seconds. |
| Cube detection | `target_mode`, `pick_region_m`, `dark_threshold`, `max_reprojection_px`, `stereo_height_tolerance_m`, `slots_m` | Default `stereo` uses stereo detection. Pick region `[xmin, ymin, xmax, ymax]` is in the arm base frame. For fixed positions use `taught` and enter four taught positions in `slots_m`. |
| Base speed and stopping accuracy | `mobile.max_linear_m_s`, `max_angular_rad_s`, `dock_xy_tol_m`, `dock_yaw_tol_deg`, `stationary_s` | Linear speed, angular speed, position tolerance, yaw tolerance, and required stationary duration, all under `mobile`. |
| Receipt confirmation | `mobile.receipt_mode`, `receipt_topic`, `receipt_timeout_s`, `on_unconfirmed` | Default `dispatch` counts completed vacuum actions. `sensor` uses a mobile receipt counter; timeout handling is `stop` or `continue`. |

## Writing `my_route.yaml`

The opening leg from the measured route uses the start X and the two 0.35 m A-spur movements. Each YAML line is one action. A positive turn is left.

```yaml
base_course: my_course.yaml
route:
  # X -> A: up the blue lane, west along the cross-aisle, south, then east into the yellow bay.
  - wait_tag: "3"
  - forward_m: 1.25
  - turn_deg: 90
  - forward_m: 1.72
  - wait_tag: "4"        # The north-wall tag is ahead on the right before the west bend.
  - forward_m: 1.05      # 1.72 + 1.05 = 2.77 m west
  - turn_deg: 90
  - forward_m: 0.84
  - wait_tag: {id: "6", required: false, timeout_s: 4.0}  # Resume on odometry if ID 6 is unavailable.
  - forward_m: 0.96      # 0.84 + 0.96 = 1.80 m south
  - turn_deg: 90
  - forward_m: 0.35
  - dock: a
```

Fresh mobile observations continue to correct odometry during travel. At an explicit required checkpoint the base stops on timeout. The optional ID 6 checkpoint logs its timeout and continues. Each dock holds until that station has finished its four transfers. The last return crosses the blue tape inbound and allows the back of the vehicle to clear it.

## Checking which configuration was loaded

From the Ubuntu project directory, these commands show route segments, computed docks, station IPs, and top-to-bottom grasp heights. `--hardware` additionally checks that all three arm IPs are set.

```bash
cd ~/Lab7_Vacuum
python3 check_course.py my_route.yaml
python3 check_course.py my_route.yaml --hardware
```

To **check the actual B-station left and right intrinsics**, load the project ROS environment on B and start the station for camera observation only. Change `station:=b` for A or C.

```bash
ros2 launch lab7_competition competition.launch.py role:=station station:=b \
  config:="$PWD/my_route.yaml" start_driver:=false prepare_driver:=false enable_motion:=false
```

Look for `Station b stereo calibration: left=..., right=...` in the startup log, or query in another terminal with the same ROS environment loaded. Paths ending in the installed `lab7_competition` package's `config/ost_left.yaml` and `config/ost_right.yaml` confirm that the bundled fallback files were loaded.

```bash
ros2 param get /lab7/b/table_vision left_yaml
ros2 param get /lab7/b/table_vision right_yaml
```
