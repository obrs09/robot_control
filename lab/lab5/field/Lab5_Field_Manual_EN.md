# Lab 5 maze | Run on the bot, start at A and turn at a tag

Connect the USB camera to the bot and keep its calibrated mounting position. The bot runs the camera, base, rectification, AprilTag detector, navigation, avoidance and recording. The workstation only transfers the ZIP, displays a text console and retrieves files. A drive started in the bot's persistent console continues after SSH disconnects. For an immediate stop, use Ctrl+C in the bot's local drive console or the lab's physical stop procedure.

At the start of each run, put the midpoint between the drive wheels at A and point the nose down the first corridor. The target may be out of view at A. The example turns left 90° in place when Tag 3 is 40 cm ahead of the wheel midpoint, then drives 20 cm and stops. Each observed tag among 1, 2 and 3 is mapped. Classic and joint runs use their respective saved `R_T_C` and the same 1280×720 handoff intrinsics.

## 1 · Transfer the ZIP and sign in from a workstation terminal

Place the current `Lab5_Field_Kit.zip` in `Downloads` on the Ubuntu workstation. Open a normal terminal. The address below is an example. Change the first line if this robot's address has changed. Enter the bot password at the prompts.

```bash
BOT=pi@198.51.100.25
scp "$HOME/Downloads/Lab5_Field_Kit.zip" "$BOT:Lab5_Field_Kit.zip" &&
ssh "$BOT"
```

Once the prompt says `pi@…`, the shell is on the bot. If the link cannot carry the ZIP, use a USB drive to copy it into the bot user's home directory as `Lab5_Field_Kit.zip`. Start at step 2 using the bot's own keyboard and terminal.

## 2 · Prepare a new session in the same bot terminal

Stop any navigation, base driver or camera driver left running from an earlier setup so the base and USB camera are available. Paste this block once per new session. The last recorded ROS domain for this bot was `66`. If the course assigned another number, change it here. All nodes in the session inherit it.

```bash
kit=$(mktemp -d "$HOME/Lab5_Maze_XXXXXX") &&
python3 -m zipfile -e "$HOME/Lab5_Field_Kit.zip" "$kit" &&
source "$kit/Lab5_field_tools.sh" &&
setup_lab5 66 &&
open_maze_console
```

Look for `BOT READY`, `localhost=1` and the session directory. The `drive` window in the bottom bar means you are inside the bot's persistent console (tmux). The course package stays in `~/create_ws` and the maze package gets a separate workspace in `~/lab5_field_ws/`. This is the only text terminal you need for the session.

The ZIP is for the Ubuntu 22.04 ARM64 lab bot with ROS 2 Humble and its course Create 2 driver. Setup checks local executables and, when needed, extracts the included ARM64 vision, camera and tmux runtime into this session's private workspace. This uses neither an online download nor sudo. If setup reports missing `create_msgs` or `create_bringup`, check the bot login and source that robot's course workspace.

## 3 · Start the base, camera and detector in the drive window

```bash
start_maze_sensors
```

This creates a second window named `sensors` on the bot and leaves `drive` ready for input. It selects a 1280×720 USB device. If several are listed, enter the number beside the mounted camera. The base, camera, single monochrome rectifier and detector all start with the same local ROS settings. Give the base a few seconds to initialize before the next step.

## 4 · Check the selected tag while the robot is stationary

Hold a print of the selected ID facing the camera with all four corners visible for about 15 seconds. You can use a handheld print for this check. The command checks Tag 3. Change the number for Tag 1 or 2.

```bash
maze_check 3
```

Look for `[1, 2, 3]`, `MATCH: 1280x720`, timestamped `Odometry` and `Bumper` headers, then the fresh-frame count and longest gap over 12 seconds. `TAG STREAM OK` means the stationary test had continuous usable observations. For `INTERMITTENT`, read the gap duration. An occasional short gap may briefly put the drive in `WAIT_TARGET`. For long gaps or `NO STREAM`, use step 8 first. Remove the temporary print and leave the real maze tags fixed. The target can be out of sight at A.

## 5 · Drive from A in the drive window

Return the drive-wheel midpoint to A and align the nose with the corridor. Run one block at a time. Use this command for **classic**.

```bash
run_maze classic target_tag:=3 turn_distance_m:=0.40 after_turn_m:=0.20 max_approach_m:=1.20
```

Use the next command for **joint**. Wait for the previous run to exit and put the robot back at A. Leave the base, camera and detector running.

```bash
run_maze joint target_tag:=3 turn_distance_m:=0.40 after_turn_m:=0.20 max_approach_m:=1.20
```

| Argument | On the floor |
|---|---|
| `target_tag` | Choose 1, 2 or 3. Only this ID triggers the turn. All three use 36h11 with a 13.6 cm outer black edge. |
| `turn_distance_m` | Forward distance from the drive-wheel midpoint to the target, in meters. `0.40` means 40 cm ahead. |
| `after_turn_m` | How far to travel along the new heading after turning. `0.20` is 20 cm. |
| `max_approach_m` | Maximum displacement from A on the approach. `1.20` is 1.20 m. Reaching this limit before the trigger stops and saves the run. |

A completed drive reports `APPROACH → TURN_LEFT → FORWARD_AFTER_TURN → STOPPING → COMPLETE`. `Tag 3 now mapped in A` records Tag 3 in the map. `AVOIDANCE` means the infrared/bumper controller has control. `WAIT_TARGET` means the controller is waiting for a usable target measurement. `APPROACH_LIMIT`, `TIMEOUT` and a Ctrl+C interruption in `drive` also save the data collected for that run.

## 6 · Return to the same console after an SSH disconnect

Open a normal workstation terminal and sign back in. At the bot's own keyboard, go directly to the second block.

```bash
ssh pi@198.51.100.25
```

```bash
source "$HOME/.lab5_bot_maze.env" && open_maze_console
```

This reattaches the existing session. If the bottom bar shows `sensors` selected, press Ctrl+B, release, then press N to return to `drive`. If the drive finished during the outage, run `show_maze_results`. To leave a run active intentionally, press Ctrl+B, release, then press D. To interrupt a drive, press Ctrl+C in `drive`.

## 7 · Pack on the bot and retrieve on the workstation

After the final drive exits, paste this in `drive`. The results include the actual trigger ID, remaining distance, measured turn, post-turn travel and full landmark matrices. The last command prints the absolute archive path.

```bash
show_maze_results
stop_maze_sensors && pack_maze_results
```

Open **another normal workstation terminal** with the workstation prompt, outside SSH. Paste the following block. The timestamp keeps each local copy separate. If the network is unavailable, use a USB drive to copy the bot's `.tar.gz` shown after `Take this file home:`.

```bash
mkdir -p "$HOME/Downloads"
scp pi@198.51.100.25:lab5_runs/latest_maze_results.tar.gz "$HOME/Downloads/Lab5_maze_$(date +%Y%m%d_%H%M%S).tar.gz"
```

Each drive's original files live **on the bot** under `$LAB/tag_turn/classic_…/` or `joint_…/`. Run `echo "$LAB"` in the bot's `drive` window for the session path. After packing, type `exit` in `drive` to end that console. The original files remain on the bot.

| File | Analysis |
|---|---|
| `run.json` | Method, full `R_T_C`, target and distance settings. |
| `trajectory.csv` | Wheel-only and vision-corrected A-frame trajectories, yaw, states and velocities. |
| `tag_observations.csv` | Per-frame tag ID, capture/receipt times, delay, forward distance and acceptance decisions. |
| `tag_map.yaml` | `O_T_M1`, `O_T_M2` and `O_T_M3` relative to A. Unmapped tags have `null` values. |
| `summary.json` | `route_complete` records route completion, `all_three_mapped` records all three tags and `map_complete` covers 1 and 2. Includes the actual trigger and travel. |
| `checks/`, `ros_logs/`, intrinsics and three configuration files | Stationary test, sensor logs, measured CameraInfo, detector settings, calibrations and avoidance parameters. |

## 8 · Check the stationary bot if images or tag TFs stall

If the robot is driving, press Ctrl+C in `drive` and wait for it to save. Leave `sensors` running and hold the test print in view. Paste this in `drive`. Each stage measures for 12 seconds. Read the image/CameraInfo exact timestamp pairs and message ages.

```bash
check_dir=$(mktemp -d "$LAB/checks/vision_XXXXXX")
python3 "$LAB/inputs/lab5_check_vision.py" --stage raw | tee "$check_dir/raw.txt"
python3 "$LAB/inputs/lab5_check_vision.py" --stage rect | tee "$check_dir/rect.txt"
tail -n 35 "$(ls -t "$LAB"/checks/sensors_*.txt | head -1)"
```

- Zero raw frames or `No such device (19)`: check the USB plug on the bot. The block below enumerates devices again, including a camera that returned as `/dev/video1` after using `/dev/video0`.
- Raw pairs arriving but no rectified pairs: read the `lab5_rectify` and detector startup messages above. Close drivers left running from an older setup and restart this session's sensors.
- Continuous rectified pairs but no fresh tag: check the 36h11 print, numeric ID, four visible corners and `MATCH: 1280x720`. If the stream is intermittent, inspect the local sensor log and CPU load. Close additional viewers.
- `WAIT_ODOM` or `WAIT_BUMPER`: look for `[CREATE] Ready.` in `sensors` and verify base power.

```bash
stop_maze_sensors && start_maze_sensors
```

After the base and camera restart, run `maze_check 3` again, substituting the actual target ID. To view the live sensor window press Ctrl+B, release, then press N. Repeat to return to `drive`.
