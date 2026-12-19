# Lab 7 run guide

## Install on the Ubuntu master

The ZIP contains one directory named `Lab7_Race_v2`. Put the entire directory on the master. For a first installation from Downloads:

```bash
unzip ~/Downloads/Lab7_Race_v2.zip -d ~
cd ~/Lab7_Race_v2
```

For an upgrade, keep your measured values in `my_course.yaml`, your commands in `my_route.yaml`, and the map/calibration files they reference. Existing files from the previous release work. The launcher reads configuration on every invocation and sends the selected version to the participating computers.

| What goes where | Contents |
|---|---|
| `~/Lab7_Race_v2/` on the master | Keep `run_lab7.py`, `run_base_only.py`, `check_course.py`, `my_course.yaml`, `my_route.yaml`, `race_profile.yaml`, `race_v2.yaml`, and the supplied subdirectories together. Run commands below from here. |
| `src/` and `maze_model/` under the project | ROS packages and the field model. The runtime map is `maze_model/map_geometry.yaml`. |
| The A, B, and C camera workstations | For automatic stereo lookup, leave each station's own intrinsics at `~/Desktop/calibration/left/left.yaml` and `~/Desktop/calibration/right/right.yaml` under its SSH user. On competition runs the master deploys code and reads the six files over SSH. |
| Optional calibration on the master | Set a station's `left_yaml` and `right_yaml` to project-relative paths such as `calibration/a/left.yaml` and `calibration/a/right.yaml`, and put its files there. Absolute paths and `~/...` refer to files on the worker that owns the device. |
| `runs/one_click/<run-id>/` on the master | `session.log` records readiness, route events and stop confirmations. Full attempts also save the workstation intrinsics collected during preparation under `calibration/a/`, `b/`, and `c/` inside the run directory. |
| `sim/`, `results/` and `gifs/` | Simulator, previous verification runs, and the three race replays. |

The master needs Python 3, PyYAML, and an existing noninteractive SSH login to each remote computer it will use. Workers use their ROS 2 Humble environment. The base needs its Create 2, bumper/odometry, and mobile camera/AprilTag inputs. For collection, the arm workstations also need their driver installations, stereo cameras and taught poses.

## Record table tags before the race

This option requires both cameras to remain fixed relative to the arm base. A moving wrist camera cannot reuse one pose across wrist movements. For each station, check the camera devices, intrinsic files, table tag ID, printed size and measured base-to-tag pose. Place the tag in that exact pose and make it visible to both cameras. No blocks are needed for recording.

From the master in the project directory, run the following with the camera PC logins already set under `stations`.

```bash
python3 run_lab7.py --record-tags
```

Only the station cameras and tag detectors start. The command collects A, B and C concurrently and exits. It needs neither a base login nor arm IPs. Use `--record-tags a`, `--record-tags b` or `--record-tags c` to update one table, including when sharing a single printed reference between tables. Add `--plan` to inspect the selected logins offline.

Wait for **Saved table calibration** on the master. Each station needs eight distinct pairs within two seconds, with at most 100 ms between sides and pose variation within 5 mm and 1.5 degrees. Camera acquisition times out after 60 seconds. A failed request leaves the previous file untouched. Recheck tag placement and retry before using the setup.

The master stores the poses in `calibration/table_tags.json` next to the root configuration directory and distributes them over SSH. Keep this file when updating the project. After configuring the robot IPs and base login, pre-build and verify the intended profile with `python3 run_lab7.py --race-v2 --prepare`. Confirm **table tags = saved** for all three stations. You can now cover or remove the table tags. Start the timed run with `python3 run_lab7.py --race-v2`.

In `my_course.yaml`, use `arm_defaults.table_tag_mode` or override it for one station. The default `auto` loads recorded poses where available and uses live detection at unrecorded tables. Choose `saved` to stop before hardware startup if any required record is missing. Choose `live` to ignore records. A malformed or incompatible record stops preparation in auto and saved modes. The same file works for all three route profiles.

Recording saves the fixed camera-to-base relationship only. The live stereo images still determine cube locations. Mobile navigation still uses its own AprilTags. Changes to the station computer, camera device assignments, intrinsics or tag reference can invalidate the record. Physical displacement can go undetected. Re-record after moving either camera, the mounting structure or the arm base, or after changing the camera pair.

## Choose a run

| Route profile | Base and all three arms | Base test only |
|---|---|---|
| Original, normal speed and in-place turns | `python3 run_lab7.py` | `python3 run_base_only.py` |
| Race v1, faster with the original turns | `python3 run_lab7.py --race` | `python3 run_base_only.py --race` |
| Race v2, clearance-checked diagonals and adaptive loading at A | `python3 run_lab7.py --race-v2` | `python3 run_base_only.py --race-v2` |

All six commands read the same route in `my_route.yaml`. The dedicated `run_base_only.py` entry always selects a single base worker. The equivalent option on the main launcher is `--base-only`. Place the base at X facing out of the bay. It follows the selected route, performs the configured tag checks, settles at each dock for `mobile.stationary_s`, waits the additional `mobile.base_test_dwell_s` (default 2 s), then continues. It crosses the tape, stops, and verifies stationary odometry. Odometry loss, the emergency stop input and required-tag timeouts still stop the test. The three station workstations can be offline. This mode has no arm, vacuum, stereo-table or cargo-counter activity and reports driving time without a cargo score.

Set `mobile.ssh_host` in `my_course.yaml` for all modes. Use `local` when the Ubuntu master itself hosts the base, or an SSH login for the base computer. For a full collection run also set `ssh_host` under each of `stations.a`, `stations.b`, and `stations.c`. A station's `ssh_host` is the computer with the cameras. Its `robot_ip` is the arm controller. Examples with command-line overrides:

```bash
python3 run_base_only.py --base local
python3 run_base_only.py --race-v2 --base user@rover
python3 run_lab7.py --race-v2 --a user@station-a --b user@station-b --c user@station-c --base local
```

Replace the example logins with your own. To check the base route offline, run `python3 check_course.py --base-only race_v2.yaml`. After entering the base host, `python3 run_lab7.py --race-v2 --base-only --plan` lists exactly which worker would run. Add `--prepare` to the desired run command to deploy and build in advance. The launcher reuses matching builds.

## Where to enter parameters

| Parameter | File and YAML key |
|---|---|
| Driving distances, turn angles, tag waits, stop order and finish | `my_route.yaml → route`. Distances are metres. Positive turns are left, negative turns are right, in degrees. A `dock: a` stops at the pose reached by the preceding commands. To move a stop on this route, edit the preceding drive/turn commands. |
| Starting pose, brick walls and finish tape | `maze_model/map_geometry.yaml → map.start, map.walls, map.finish_line`. The model starts at `[0, 0, 90]` and +y points out of the bay. `my_course.yaml → map` can override individual fields, including clearance and the finish reference. |
| Station dock reference | `my_course.yaml → stations.a/b/c.dock`, in map metres and yaw degrees. Used by map-planned navigation and as a reference for simulation fixtures. For the supplied command route the driving commands set the actual stop. |
| Base login, camera and tag map | `my_course.yaml → mobile.ssh_host, video_device, camera_yaml, base_from_camera, tag_world_poses`. `camera_yaml: auto` uses the supplied Lab 5 mobile intrinsics. Set a file path to use the calibration for your base camera. |
| Base speeds, docking tolerances and duration | `my_course.yaml → mobile.max_linear_m_s, max_angular_rad_s, dock_xy_tol_m, dock_yaw_tol_deg, stationary_s, base_test_dwell_s`. The two race profiles override the default speeds. An explicit `mobile` override in `my_route.yaml` takes priority for all profiles. |
| Three arm controllers and camera PCs | Set `ssh_host` for the computer and `robot_ip` for its arm under each of `stations.a`, `stations.b` and `stations.c` in `my_course.yaml`. |
| Each stereo pair and table tag | `my_course.yaml → stations.a/b/c.left_device, right_device, left_yaml, right_yaml, tag_id, base_from_tag_xyz_m, base_from_tag_quat_xyzw`. Each workstation uses its own pair. |
| Vacuum pickup, stack and chute | `my_course.yaml → arm_defaults` for shared values. Override the same key under `stations.a`, `stations.b` or `stations.c` for an individual arm. Teach `chute_tcp_m` (release TCP), `stack_base_m` (centre of the empty support), `grasp_tcp_z_m`, and `observation_tcp_m` in that arm's base frame, in metres. The supplied numbers are starting values. |
| Competition tuning | `race_profile.yaml` for v1, `race_v2.yaml` for v2. The v2 controls are described below. |

The [camera and YAML reference](Lab7_Camera_Calibration_and_YAML_Configuration.md) covers the camera file lookup and remaining arm settings.

## Identify the camera computer and arm controller

1. Use the SSH login for the Ubuntu computer connected to the cameras as `stations.a.ssh_host`. With an existing SSH alias, run `ssh station-a 'whoami && hostname -I'` from the master, replacing `station-a` with your alias. Pick the address reachable from the master. A bare IP uses your SSH defaults. Use `local` if that camera pair and the arm driver are on the master.
2. Open [A's UFACTORY Studio](http://198.51.100.23:18333) and go to **Settings → My Device → Device Info**. Match the arm's serial number and read its IP address. Enter the controller IP reachable from the camera computer as `robot_ip`. Omit the username, protocol and web port. Lab 6 used `198.51.100.23` as the driver default. Verify it here because a forwarded browser address can differ from the controller IP. [UFACTORY Studio manual](https://docs.ufactory.cc/user_manual/ufactoryStudio/7.settings.html)
3. Check B and C separately. The sketch lists `198.51.100.21` and `198.51.100.22` without confirmed device roles. Replace each `null` with the corresponding controller IP for a full run. Run `python3 check_course.py my_route.yaml --hardware` to check the local address settings. This command checks configuration only. The base-only test can run with all three controller IPs unset.

Edit the existing fields in `my_course.yaml`. The example below puts the base on the master. Replace the example SSH usernames and hostnames with the appropriate logins.

```yaml
mobile:
  ssh_host: local
  base_test_dwell_s: 2.0
stations:
  a:
    ssh_host: user@station-a
    robot_ip: null  # Set to 198.51.100.23 if confirmed in Device Info.
  b:
    ssh_host: user@station-b
    robot_ip: null
  c:
    ssh_host: user@station-c
    robot_ip: null
```

## How the race runs

- A starts stacking beside the taught chute. When the vehicle is confirmed stationary at A, the system stops requesting new layers. If a block is held and the arm can still redirect at travel height, it carries the block to the chute. If stack descent has started, it completes that placement and records its layer. The arm then delivers remaining table blocks using fresh stereo observations and unloads the remembered stack from the top. The chute and stack poses are taught in arm coordinates.
- The arm can move from the final loose block's post-release retreat straight to the remembered stack. This removes one return to the observation pose. B and C continue staging in parallel. The vehicle waits for all four configured delivery confirmations before leaving each station. On hardware the supplied `receipt_mode: dispatch` counts completed arm deliveries. Select `sensor` only with a working receiving counter. The simulator counts blocks in the vehicle.
- The route planner trims eligible consecutive forward/turn/forward commands, checks the full chord against rectangular walls and field bounds, and can pass intermediate points without stopping. Required tag stops, marked optional tag waits, docking poses and headings, turnarounds, and the finish are preserved. `my_route.yaml` still defines the original waypoint distances.

| Setting | What to edit |
|---|---|
| `my_course.yaml` | Map, wall rectangles, tag poses, SSH logins, camera files, arm IPs, chute TCP and stack base for each station. |
| `my_route.yaml` | Forward distances, turns, tag checks, docking order and finish. |
| `race_v2.yaml → stations.a.stage_until_docked` | `true` enables A's early switch. Set `false` to finish the whole stack before loading. |
| `race_v2.yaml → mobile.corner_cut_m` | Maximum trim on each leg of a bend, in metres. `0` preserves the original driving commands. The supplied 0.32 m cap yields 0.14–0.16 m per side on the supplied course. |
| `my_course.yaml → map.clearance_m` | Minimum planned centre-to-obstacle distance. The model uses 0.235 m for a 0.167 m chassis radius. Actual clearances depend on the surveyed walls and tracking error. |

## Recorded results

Times run from the start signal to crossing the finish line in MuJoCo 3.3.7. Seed varies the initial table block positions. Both profiles used the same simulated field, stereo pipeline and timing rule.

| Cube seed and profile | Finish time | First receipt at A | Fourth receipt at A | Cargo at finish | Vehicle–wall contacts |
|---|---:|---:|---:|---:|---:|
| 29, previous race | 7:07.00 | 1:56.75 | 2:55.20 | 12/12 | 0 |
| 29, race v2 | 5:41.60 | 0:49.85 | 1:54.40 | 12/12 | 0 |
| 37, race v2 | 5:41.25 | 0:49.60 | 1:54.05 | 12/12 | 0 |

With seed 29 the vehicle docked at A at 35.65 s. A had staged one block. It redirected the held block at 39.80 s, delivered two loose blocks, and unloaded the remembered layer. B and C each staged four. Across the four driving legs, ten corner traversals were shortened. The planned distance fell from 17.880 to 16.966 m. Hardware timing and physical wall positions still need a field run.

## Replay and reproduce

The three GIFs in `gifs/` show the [full run](gifs/Race_v2_Full_Run.gif), the [A handoff](gifs/Race_v2_A_Handoff.gif), and the [first turn side by side](gifs/Race_v2_Corners.gif). Both turn clocks start as the vehicle crosses the same entry gate. The GIFs replay recorded poses and events. Each corresponding `results/` directory contains the effective course, physical outcome, event log, arm steps, and pose trace.

```bash
python3 check_course.py race_v2.yaml
python3 sim/run.py --cpu-vision --config race_profile.yaml --seed 29 --out results/v1_seed_29
python3 sim/run.py --cpu-vision --config race_v2.yaml --seed 29 --out results/seed_29
python3 sim/run.py --cpu-vision --config race_v2.yaml --seed 37 --out results/seed_37
python3 sim/race_replay.py all
```

To reproduce the base-only tests, run the following from the same directory. The simulator uses the selected field walls, mobile landmark model and empty vehicle. It creates no arm actuators or workstation cameras.

```bash
python3 sim/run.py --base-only --config my_route.yaml --out results/base_only_regular
python3 sim/run.py --base-only --config race_profile.yaml --out results/base_only_race1
python3 sim/run.py --base-only --config race_v2.yaml --out results/base_only_v2
```

All three finished with confirmed stops at A, B and C, zero arm commands and zero vehicle–wall contacts. Simulated times from start to finish-line crossing were 2:48.85 (normal), 2:28.40 (race v1), and 1:54.15 (race v2). The extra dwell was 2 seconds per station. See the matching `events.json` for individual dock poses and tag confirmations. Real hardware and remote ROS bringup require field verification.

The headless simulator uses MuJoCo, NumPy, SciPy, OpenCV and PyYAML. The replay also uses Pillow. Simulation runs entirely on the master without a ROS installation or a connection to the robots.
