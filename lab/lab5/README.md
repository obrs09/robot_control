# Lab 5 Final Code

交作业时保留整个文件夹。完整的 ROS 2 源码在 [src/my_package](src/my_package/)，复算两套标定的数据在 [calibration](calibration/)，11 月 17 日在机器人上使用的现场包在 [field](field/)。

## Code by lab part

In the table, node filenames refer to [src/my_package/my_package](src/my_package/my_package/). Launch files and ROS parameter files are in the package's [launch](src/my_package/launch/) and [config](src/my_package/config/) directories.

| Lab part | Files | What they do |
|---|---|---|
| 1.1–1.2 Camera and AprilTags | [camera_handoff.yaml](field/camera_handoff.yaml), [lab5_apriltag_params.yaml](src/my_package/config/lab5_apriltag_params.yaml) | Intrinsics used on the robot, detector settings, tag sizes and IDs. |
| 1.3 Classic calibration | [lab5_head_eye_collect.py](src/my_package/calibrationdata/lab5_head_eye_collect.py), [lab5_original_four_and_photo.py](calibration/classic/lab5_original_four_and_photo.py) | Collect the transforms, then reproduce the final four-group average with the handoff photo. The two helper scripts are beside the offline calculation. |
| 1.3 Joint calibration | [lab5_joint_calibration.py](src/my_package/my_package/lab5_joint_calibration.py), [recompute_joint.py](calibration/joint/recompute_joint.py) | Collect bench data and fit both transforms with a fixed height difference. The offline entry reruns the same solver on the five groups selected for the final maze. |
| 2.1 Visual localization | `lab5_recorder.py`, `lab5_math.py`, `lab5_part2.launch.py` | Compute and record the robot pose from the tag observation and the bench calibration. |
| 2.2 Goal trials | `lab5_single_goal.py`, `lab5_recorder.py`, `vel_mux.py`, `lab5_part2.launch.py` | Drive a target pose and record the observations, errors and stop reason. |
| 2.3 Priority arbitration | `vision_pose_estimator.py`, `lab5_route_controller.py`, `obstacle_avoidance_light.py`, `lab5_safe_mux.py`, `vel_mux.py`, `lab5_mux.yaml` | Generate and select velocity commands in the order obstacle avoidance, vision, then wheel odometry. |
| 2.4 Final maze | `lab5_tag_turn.py`, `lab5_tag_navigation.py`, `lab5_tag_turn.launch.py`, `lab5_bot_sensors.launch.py`, `lab5_maze_perception.launch.py` | Drive from A, turn left at the target tag distance, advance and stop. The run records the trajectory and the observed tag poses. |

## Reproduce the final calibrations

在本文件夹打开终端。使用安装了 NumPy、SciPy 和 PyYAML 的 Python 3；Windows 可把下面的 `python3` 写成 `python`。

```sh
python3 calibration/classic/lab5_original_four_and_photo.py
python3 calibration/joint/recompute_joint.py
```

- **Classic** uses groups 1, 2, 4 and 5 from November 13 (20 frames each). The handoff photo served first to rank the possible placements, then as a fifth input with the same weight as one group. The selected signs assign groups 4 and 5 the same nominal placement. The program writes `calibration/classic/output/R_T_C_four_plus_photo.npy`. The archived matrix, per-group results, and the recorded and assumed placements for all 81 selected frames are in [reported](calibration/classic/reported/).
- **Joint** uses groups 2, 4, 7, 8-near and 9 (90 frames). The [selection](calibration/joint/inputs/selected_fit.json) records the exact TF timestamps, the poses originally entered and the sign choices used for the fit closest to reference B. The script reads the original 200-frame CSV, prints `R_T_C` and the bench tag's `O_T_M`, and checks them against the archived matrices.

## Choose the parameters

- **Bench, Parts 2.1–2.2.** Pass the absolute path to [bench_classic.yaml](calibration/classic/bench_classic.yaml) or [bench_joint.yaml](calibration/joint/bench_joint.yaml) as the `test_calibration` launch argument to use the corresponding final fit. Each file contains both the camera pose and the bench Tag 1 pose. Use [camera_handoff.yaml](field/camera_handoff.yaml) for the camera intrinsics. The original `lab5_vision.yaml` also contains an earlier example camera pose.
- **Robot, Part 2.4.** [Lab5_Field_Kit.zip](field/Lab5_Field_Kit.zip) contains the on-board launch helpers and the Chinese and English field manuals. Both `run_maze classic` and `run_maze joint` use the same route code. The two camera poses are in [lab5_tag_turn_calibrations.yaml](src/my_package/config/lab5_tag_turn_calibrations.yaml). Each run estimates the maze tags in the frame rooted at A.
