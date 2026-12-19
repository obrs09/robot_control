# Lab 7 · Three-station vacuum collection

Start with the [Lab 7 run guide](RACE_V2.md) for installation, all six run commands, hardware settings and verification results. Run **`python3 run_base_only.py`** to test just the vehicle on the original route. Add **`--race-v2`** to test the diagonals. For a full v2 run, use **`python3 run_lab7.py --race-v2`**. For the original full collection run at normal speed, use **`python3 run_lab7.py`**.

Edit **`my_route.yaml`** for the base's distances, turns, checkpoints, and docking order. It loads the field, arm IPs, vacuum, chute, and stack poses from **`my_course.yaml`**. Race tuning is in **`race_v2.yaml`**. The route examples below show the operator's commands before the v2 planner joins eligible corners. The previous race profile is available with `--race`.

For fixed table cameras, run `python3 run_lab7.py --record-tags` once with the reference tags visible. Follow the [pre-race camera guide](RACE_V2.md#record-table-tags-before-the-race) to check the saved poses before removing the tags.

## Driving commands

The field route visits A, B and C in that order. Up on the sketch is +y. Positive turns are left. The 0.35 m entry at A is eastbound and its return is westbound. The A leg from the editable route is shown below.

```yaml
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

| Command | Base action |
|---|---|
| `forward_m: 1.20` | Travel forward 1.20 m using localization feedback to reach the distance. |
| `turn_deg: 90`, `turn_deg: -90` | Turn left or right 90° in place, relative to the previous segment's planned heading. |
| `wait_tag: "3"` | Wait for a fresh accepted observation captured after the base stops. A required timeout ends the run. |
| `wait_tag: {id: "6", required: false, timeout_s: 4}` | Wait up to four seconds, record a skip on timeout, then continue on odometry. |
| `dock: a` | Stop at the accumulated position and heading and wait for A to load four cubes before the next command. B and C work the same way. |
| `finish: true` | Last command: after the final station, cross the actual finish line and stop. |

The route starts at X, coordinates [0, 0], facing +y. The field loader reads 18 boundary faces, the finish tape and six wall landmarks from the maze model export. Segment preflight includes the 0.235 m planning clearance. In the simulator the three chutes stay fixed when the route changes.

**Calibration en route.** The base fuses registered tags throughout the drive. IDs 3 and 4 are required at their stops. Tag 6 is optional. The six nominal tag poses come from the reconstructed walls. Replace individual poses with measured [x, y, z, qx, qy, qz, qw] entries under `my_course.yaml` → `mobile.tag_world_poses`. The six prints share the nominal Lab 5 size of 0.136 m. Workstation camera intrinsics, arm-base poses and taught chute TCPs are configured independently.

Run `python check_course.py my_route.yaml --hardware` to print the complete route, IPs and offsets between the planned stops and the model outlets. Passing `my_course.yaml` instead selects automatic path planning on the same maze.

## Measured field run

| Leg | Commanded travel | Destination centre [x, y] m |
| --- | --- | --- |
| X to A | 1.25 north, 2.77 west, 1.80 south, 0.35 east | [-2.42, -0.55] |
| A to B | 0.35 west, 1.80 north, 2.77 east, 1.76 north, 0.45 west | [-0.45, 3.01] |
| B to C | 0.45 east, 1.08 south, 0.65 east | [0.65, 1.93] |
| C to finish | 0.65 west, 1.50 south, then 0.25 south | [0.00, 0.18] |

After 1.50 m of the last southbound leg the base centre is at y = 0.43 m. The tape is at about 0.42 m. The last 0.25 m brings the nominal centre 0.24 m beyond the tape. The controller records the timed crossing and checks at least 0.18 m of final centre clearance when the vehicle settles.

The measured-field records are in `runs/measured_field` and the replay is in `gifs/measured_field`. The mobile-tag simulation uses the 1280 × 720 rectified camera, pose, wall occlusion and a minimum projected edge of 40 pixels. The reconstruction estimates tag height and print rotation. Hardware operation still requires the actual camera alignment and arm-frame teaching.

| Measured-field simulation | Cargo at the finish | Crossing time | Behaviour |
| --- | --- | --- | --- |
| Normal, seed 7 | 12 of 12 | 594.45 s | All three arms stacked four. Confirmed checkpoints 3, 4 and 6. No wall contact. |
| ID 6 hidden, seed 11 | 12 of 12 | 594.35 s | Logged the optional timeout and continued. No wall contact. |
| All mobile tags hidden | No departure | — | Aborted at the required ID 3 checkpoint after 8.1 s. |

The normal replay finished with its physical base centre 0.223 m beyond the tape. Each station unloaded its four layers from top to bottom using stack memory. The hardware default waits for the arm's completed actions. Hardware confirmation of actual cargo requires the configured receiving sensor.

To reproduce the optional-tag fault, append `--hide-tag 6 --seed 11` to the simulator command. For the missing-start case, use `--fault no_tags`. The three records are in `runs/measured_field`, `runs/field_optional_missing`, and `runs/field_no_tags`.

## Earlier example maps

| Run | Received | Measured crossing time (simulation seconds) | Penalty | Result |
|---|---:|---:|---:|---|
| Handwritten distances, turns, three tag checkpoints, seed 7 | 4 + 4 + 4 | 597.00 | 0 | 12 items crossed on board |
| Automatic planning, default map, A → B → C, seed 7 | 4 + 4 + 4 | 565.60 | 0 | 12 items crossed on board |
| Two walls changed, B → A → C, seed 19 | 4 + 4 + 4 | 587.95 | 0 | 12 items crossed on board |
| A top-layer vacuum miss, allow other stations | 0 + 4 + 4 | 484.95 | 120 | A's stack top is unknown; skip its remaining layers. Score 604.95 s. |
| Vacuum miss with stop on missing item | 0 | — | — | Receipt timeout at first station ends the attempt. |
| Missed pickup during initial staging | 0 | — | — | A still sees the cube in its pick area; attempt ends without any station loading. |
| Emergency stop after a staging pickup | 0 | — | — | Attempt ends without dispatching the next item or station. |

On the default automatically planned map, all stations issue their first staging action 0.35 s after the start. The last station completes its four-layer stack at 136.05 s. In the physics engine, each station's four cubes share XY and stand in layers. There are 12 staging and 12 chute drops; loading unpacks each stack 4 → 3 → 2 → 1 without camera reads during that phase. Under the same map, seed, and speed, the older direct-loading run took 482.75 s; the two-pick workflow adds 82.85 s.

The handwritten route replay is `gifs/Lab7_Command_Route.gif`; the map shows the three tags and the right panel shows the current command, calibration checkpoints, and loaded count. Route and measured simulation records are in `runs/command_route/`. In `runs/route_no_tags/`, all mobile tags are blocked and the run ends at the first checkpoint timeout without loading.

GIFs are in `gifs/`. `Lab7_Parallel_Staging.gif` shows the three arms stacking four layers concurrently; `Lab7_Blind_Unstack.gif` shows one station unstacking with remembered IDs and grasp heights. The four wood colors distinguish cubes; the close-up view is for observers only. `Lab7_Stereo_Detection.gif` shows A's actual left and right simulation images and threshold masks; gray indicates the simulated chute and stack blind area, and matching numbered circles identify pairs. Three other clips show the full run, one pick-and-place, and chute loading. Additional default-map seeds 29, 37, and 101 all achieved 12/12; see `runs/staging_seed_checks.json`. No chassis-wall contact was recorded in the five normal runs. Crossing time is measured when the base localization reference point crosses the finish-line segment; the base continues to the configured final pose, so total logged time is slightly longer. If the judge requires the entire vehicle to cross, shift the timing line along the course accordingly.

## Reproduce the simulation

Run in the extracted `Lab7_Vacuum` directory. The tested environment was Python 3.12 and MuJoCo 3.3.7; use your own Python environment.

```bash
python -m pip install -r sim/requirements.txt
python check_course.py my_route.yaml
python sim/run.py --config my_route.yaml --seed 7 --out runs/my_run
python sim/replay.py --run runs/my_run --out gifs/my_run --overview-only
python -m unittest discover -s tests -v
```

The same commands work in Windows PowerShell. On headless Linux with EGL drivers, first run `export MUJOCO_GL=egl`. Reproduce the second map with:

```bash
python sim/run.py --config runs/alternate/course.yaml --seed 19 --out runs/my_alternate
```

Simulation and ROS share the task state machine, map planning, chassis feedback control, stereo matching, and vacuum waypoints. Stereo inputs are actual MuJoCo-rendered left and right images; image matching and triangulation produce target coordinates. Workstation stereo uses ideal extrinsics. The handwritten route uses wheel odometry with scale and turn drift, and creates geometric TF observations delayed by 0.10 s when all four corners of a known tag are in the Lab 5 calibrated field of view, face the camera, and are unobstructed by walls. The controller uses the same pose fusion code as hardware. Mobile tag detection is not simulated pixel by pixel; the older automatic-planning example uses simulated ground-truth localization. The six-joint model uses Week 1 D-H parameters; joint servos track solved targets, and a vacuum constraint is created only when the cup is sufficiently close to a cube. After release, gravity and contact determine whether the cube slides into the bin; it counts after staying there 0.30 s. An open chute represents the connecting tube. The model omits actual pressure, soft-cup deformation, link collisions, tire slip, and on-site calibration errors. Simulation calls control logic and the MuJoCo adapter directly; it does not run Ubuntu ROS 2 communication or the Lite 6 vendor driver.

## Configure for the site

Deploy the project with `my_route.yaml`, `my_course.yaml` and `maze_model/map_geometry.yaml` together. The project-directory lookup prefers the route and then the course. Outside that directory the installed package uses the self-contained `config/field_route.yaml`. After editing the project and before reinstalling, refresh that snapshot with `python check_course.py my_route.yaml --export src/lab7_competition/config/field_route.yaml`. The older example remains at `config/course.yaml`.

| Change | Configuration | Units or meaning |
|---|---|---|
| Map and walls | `maze_model/maze.yaml` | Edit the common road width, measured centre lines and equipment. Run `python maze_model/build_model.py` to refresh the metric YAML and scene. |
| Start, docks, finish | `map.start`, `stations.a.dock`, etc., `map.finish` | `[x, y, yaw_deg]`; map x is 0°, counterclockwise positive. Use the **base reference point** and heading when the bin can actually receive an object. |
| Finish line, visit order | `map.finish_line`, `visit_order` | Two line endpoints; set the finish pose on the far side. |
| Base size, speed, localization | `map.clearance_m`, `map.resolution_m`, `mobile` | Clearance is the base's circumscribed radius plus tracking margin. Planning inflates walls; turn tracking may use 1 cm of that margin. |
| Station computers and controllers | `stations.a.ssh_host` and `stations.a.robot_ip`, likewise for B/C | A's Studio address is `198.51.100.23:18333`. Confirm the controller IP and the camera computer's SSH login separately. See the [connection steps](RACE_V2.md#identify-the-camera-computer-and-arm-controller). |
| Workstation cameras | `left_device`, `right_device`, `left_yaml`, `right_yaml` | Local device names and **monocular** intrinsics. The Lab 2 example uses 1280 × 720, YUYV, 30 Hz. |
| Workstation AprilTag | `left_tag_params`, `right_tag_params`, `tag_id`, `tag_size_m` | Both cameras see one fixed table tag; size in meters. Each computer can reuse its Lab 2 parameter files. |
| Table to arm | `base_from_tag_xyz_m`, `base_from_tag_quat_xyzw`, `tcp_rpy_rad`, `workspace_min_m/max_m` | Tag-to-arm-base translation and rotation, quaternion xyzw; tool RPY in radians, workspace in meters. |
| Grasp height | `grasp_z_source`, `grasp_tcp_z_m`, `table_z_m`, `press_m` | Default `fixed` retains Lab 6's 0.0175 m. `cube_height` uses table + cube − press; `camera` checks visual height against the range and subtracts press. |
| Blind stack point | `stage_at_start`, `stack_base_m` | Enabled by default. Enter `[x, y, z]` in meters in the arm base frame. XY is the shared stack center, Z is the **empty support surface height**. Leave the stack point empty initially and ensure it supports four cubes. Override per station as needed. |
| Cube and layer height | `cube_height_m`, `press_m`, `stack_release_gap_m` | Measured height of the four equal-size cubes, cup press, and placement gap, in meters. Layer n top Z = support Z + n × cube height. Subtract press for picking and add gap for placement. |
| Chute and observation | `chute_tcp_m`, `travel_z_m`, `approach_dz_m`, `observation_tcp_m` | Teach each station's **absolute TCP XYZ** at release. The observation position must be at least at travel height and show all four pick points to both cameras. Changing grasp Z does not change chute Z. |
| Visual pick range | `pick_region_m`, `dark_threshold`, `max_reprojection_px`, `stereo_height_tolerance_m` | The detector extracts dark connected components on a light table. Defaults: grayscale threshold 80 and max reprojection error 3 px per side. Four objects may move within the region; grasp after three new stereo pairs are stable. |
| Known pick positions | `target_mode: taught`, `slots_m` | Teach four base-frame points if objects always occupy fixed positions. In default stereo mode these coordinates only place simulation objects; real grasping uses stereo output. |
| Simulated fixture geometry | `maze_model/maze.yaml` → `stations.*.inlet_m`, `outlet_m` | Floor projections of both ends define the fixed chute heading. The grasp and release use taught coordinates in each arm base. |

`arm_defaults` is shared by three stations; a matching key under a station overrides it. Values below illustrate the format only:

```yaml
stations:
  b:
    dock: [2.56, 2.69, 90]
    robot_ip: 192.168.1.22
    chute_tcp_m: [0.335, 0.010, 0.067]
    stack_base_m: [0.277, -0.066, -0.005]   # bare support centre, arm base frame
    cube_height_m: 0.025
    observation_tcp_m: [0.310, 0.118, 0.150]
    left_device: /dev/video0
    right_device: /dev/video2
```

When both intrinsics are `auto`, the program looks on **the computer launching the station** for `~/Desktop/calibration/left/left.yaml` and `~/Desktop/calibration/right/right.yaml`. If neither exists it uses the package's Lab 6 `ost_left.yaml` and `ost_right.yaml`; if only one exists it reports the missing side. Each physical camera should use its own calibration. Known files may be specified as absolute paths or paths relative to `my_course.yaml`. Explicit filenames in older configurations still work.

AprilTag files are similarly paired: `~/Desktop/apriltag_left_params.yaml` and `~/Desktop/apriltag_right_params.yaml`. If both are absent, Lab 7 uses the station's `tag_id` and `tag_size_m`. Set both `left_tag_params` and `right_tag_params` to `course` to always use those values. With external files, the node reads detector tuning and the measured size for the matching ID, publishing separate TFs such as `a_tag_left` and `a_tag_right` for the same table tag. Make the tag visible to both cameras at startup.

```bash
python check_course.py my_route.yaml --hardware
python sim/run.py --config my_route.yaml --seed 7 --out runs/my_layout
```

The handwritten route uses `odom_tags`; the original map example uses `odom_start`. Both anchor the first odometry reading to the start pose. Mobile sensor launch uses Lab 5 camera calibration and tag parameters. Printed numeric IDs are TF names by default. If the TF name is `dock_a` and the printed ID is 17, set `tag_ids: {dock_a: 17}` under `mobile`. `mobile.tag_size_m` is the measured black-square side length. In map mode with an existing global localizer, `tf` can read `map → base_link`.

## Manual ROS 2 Humble launch reference

The [one-click commands](RACE_V2.md#choose-a-run) handle deployment and launch from one Ubuntu master. The individual ROS commands below are for manually starting a full collection setup.

Extract into each machine's home directory. Use the same ROS_DOMAIN_ID, ensure mutual discovery, and synchronize clocks. Reuse the course Create 2, camera, and xArm ROS 2 Humble workspaces. Build once on each machine; replace `~/Desktop/student`, the Lab 6 recorded path, as appropriate.

```bash
cd ~/Lab7_Vacuum
source /opt/ros/humble/setup.bash
source ~/Desktop/student/install/setup.bash
colcon build --symlink-install --base-paths src
source install/setup.bash
```

Source the environment in each new terminal and enter `~/Lab7_Vacuum`. The commands below use the same route and hardware configuration.

To first reproduce the newer Lab 6 single-cube detection, place one cube on the table and run these commands in separate terminals to start the cameras and inspect detection. The default `detector_package:=lab6_pick_place` publishes the `CubeDetection` used by the action server. A custom package's `stereo_cube_world_manual` must publish that message too.

```bash
ros2 launch lab6_pick_place lab6_all.launch.py start_driver:=false start_fk:=false enable_motion:=false
ros2 topic echo /stereo/cube_detection --once
```

1. Start the nodes on each workstation. This is A; change `station:=a` to `b` and `c` on the other two machines.

   ```bash
   ros2 launch lab7_competition competition.launch.py role:=station station:=a config:="$PWD/my_route.yaml" enable_motion:=true
   ```

   Startup connects to that station's IP, enables the servo, and sets position mode. A controller error exits preparation; follow laboratory procedures before restarting. Add `start_driver:=false` if the driver already runs in the correct namespace, `prepare_driver:=false` if manually enabled, or `start_cameras:=false` if camera and tag nodes already publish the expected topics. For camera-only observation, add `start_driver:=false enable_motion:=false`. Before work starts, place each arm so it can see the four objects on its table.

2. On the base, start Create 2, USB camera, and AprilTag detection in one terminal. Add `start_base:=false` if the base is already running, or `start_camera:=false` if another driver publishes `/camera/image_raw` and `/camera/camera_info`. With a complete Lab 5 mobile perception and base setup already running, start the competition controller directly. Point `camera_info_url` to the actual intrinsics when replacing the camera. Exit the older Lab 4/5 velocity arbitrator so the Lab 7 arbitrator publishes final velocity.

   ```bash
   ros2 launch lab7_competition mobile_sensors.launch.py config:="$PWD/my_route.yaml"
   ```

   Start the competition controller in another terminal:

   ```bash
   ros2 launch lab7_competition competition.launch.py role:=base config:="$PWD/my_route.yaml" enable_motion:=true
   ```

   ```bash
   ros2 action list -t
   ros2 topic echo /lab7/a/table_objects --once
   ros2 service call /lab7/start std_srvs/srv/Trigger '{}'
   ros2 topic echo /lab7/status
   ```

3. After `/lab7/start`, the base drives while all three stations pick from their original areas and place blindly at their stack points. In stereo mode, once the arm withdraws, three new image pairs confirm that the cube left its original pick location. Each station records the cube ID, original pick coordinates, layer, stack-top coordinates, and placement and repick TCPs. `taught` advances using taught original positions and action completion. Once the base is stationary and all four station cubes are registered, the arm uses remembered stack-top positions to load the chute top down. Actions, observations, and counts are logged under `~/lab7_runs/`. Stop the run in software with `ros2 service call /lab7/stop std_srvs/srv/Trigger '{}'`; use existing station facilities for physical emergency stop. The ROS controller listens for station stop states and `/lab7/estop`. An emergency stop ends the attempt. For a new legal attempt, restart competition nodes, return the base to the start, and reconfirm station readiness.

| Interface | Purpose |
|---|---|
| `/lab7/a/table_objects`, `geometry_msgs/msg/PoseArray` | All matchable A-station points before stability filtering, in `a_base`, meters. |
| `/lab7/a/stage_cube`, `/lab7/a/staging_enabled` | Staging uses a separate heartbeat and accepts only a station pick-area target to the next layer at its stack point. |
| `/lab7/a/pick_place_cube` | Compatible with `lab6_pick_place/action/PickPlace`. In initial-staging mode accepts only the recorded stack top and station chute. A docked heartbeat is required throughout motion. |
| `/lab7/a/ufactory/set_vacuum_gripper` | Original vacuum service; retain `wait=False` and confirm command execution through the completed driver call. |
| `/lab7/a/docked`, `/lab7/drive_enabled` | Station loading and base driving authorization. The relevant motion stops when its heartbeat expires. |
| `/lab7/received_total`, `std_msgs/msg/UInt32` | Optional cumulative on-board receipt counter. Start with an empty base and continuously publish the baseline and updated count (5 Hz or more recommended). |

## Confirming receipt on hardware

The chute and stack are both in the stereo blind area. Actual placement depends on taught coordinates, cup press, and cube thickness. The original pick location clearing and completed driver actions can be recorded, but the cameras cannot verify slipping or toppling at the stack. Check coordinates against actual cube thickness and support surface before the start. If an arm or support surface changes, update that station separately. Before a new run after interruption, empty the stack point, reset the cubes, and restart competition and station nodes so physical and remembered stacks agree.

This Lab 6 vacuum system has no pressure confirmation. Default `receipt_mode: dispatch` updates the stack top after a complete unstack-and-drop action; the judge counts actual hardware receipts. An independent on-board sensor is needed for a received-item count.

With such a sensor, set `receipt_mode` to `sensor` and connect its cumulative count to `receipt_topic`. Alternatively enable the included visual counter. Aim the bin camera at a fixed, narrow entrance with clear contrast and add the following under `mobile`. Adjust the ROI to the **on-board entrance** and verify on site that each cube triggers exactly once. The node counts only after continuously seeing clear → blocked → clear. ROI coordinates are pixels; values are examples.

```yaml
  receipt_mode: sensor
  receipt_camera:
    image_topic: /bin_camera/image_raw
    roi_xywh: [200, 130, 40, 14]
    dark_threshold: 85
    clear_fraction: 0.12
    blocked_fraction: 0.45
    samples: 2
```

In sensor mode, new evidence is measured against the count baseline from before each action, so a cube arriving while the arm withdraws can still be recognized. On receipt timeout, `on_unconfirmed: stop` ends the run. With `continue`, if the action completed and the counter is online but did not confirm the item, the controller retains the unconfirmed stack memory and moves to the next station. The top cube may still be in place, so the station does not descend to another layer. Each missing item incurs 30 seconds. Lost visual targets, chassis displacement, controller errors, or emergency stop end the current attempt. On-board counting measures entry only; if an object falls off during competition, the judge's final count prevails. Simulation also checks actual onboard objects at crossing and at the end.

## Sources and validation limits

- `src.zip` supplied Week 1 `lab6_fk`. Its actual implementation accepts joint angles and returns orientation in degrees. That behavior is retained, and inconsistent unit comments corrected. Unit tests reproduce the experimental output for your six inputs including 51.7°.
- `lab6_final/pick_place_server`, `grasp_geometry.py`, and `lab6_all.launch.py` supplied final vacuum actions, fixed height, hold time, and calibration. Lab 7 adds station namespacing, docked heartbeat, independent chute TCP, and return to observation position to the original action server. The single-station Lab 6 compatibility launch remains.
- Two launch files in `code_update` supplied Lab 2 workstation camera and AprilTag configuration, with install paths resolved by ROS package name. `stereo_cube_world_manual.py` connected-component filtering and calibration geometry are shared by Labs 6 and 7. The single-cube entry chooses the highest pixel area × fill ratio and shows Canny/Hough edges in the debug image. The competition entry retains all candidates, removes large hollow markers, and uses workspace, table height, reprojection, and one-to-one matching to locate four objects.
- Lab 5 six-zone infrared avoidance, velocity priority, fail-safe stopping, and tag/odometry transforms remain. The single left-turn demonstration was replaced with configurable map planning and a three-station task state machine.
- Six simulations' `result.json`, `events.json`, `arm_steps.json`, `course.yaml`, and `trace.npz` are under `runs/`; GIFs rerender saved traces only. Simulation uses a virtual bin receipt counter. `physical_stacks_before_loading` records the 3D centers of each station's four physical rigid bodies before unstacking, for validation only. `staged` and `unstacked` in `events.json` record logical IDs and heights placed and picked. The on-board ROI node has only had debounce logic tested. The Linux ROS graph, three IPs, hardware calibration, and emergency-stop hardware chain require laboratory verification.

Vendor driver launch parameters and service switches can be checked against the official Humble source: [driver launch file](https://github.com/xArm-Developer/xarm_ros2/blob/humble/xarm_api/launch/_robot_driver.launch.py) · [service configuration](https://github.com/xArm-Developer/xarm_ros2/blob/humble/xarm_api/config/xarm_params.yaml).
