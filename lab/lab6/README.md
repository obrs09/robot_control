# Lab 6 · 双目定位与抓取

| 用途 | ROS 2 包 | 启动文件 |
|---|---|---|
| 单独定位方块 | `my_package` | [stereo_only.launch.py](src/my_package/launch/stereo_only.launch.py) |
| 定位并提供抓取服务 | `lab6_pick_place` | [stereo_lab2.launch.py](src/lab6_pick_place/launch/stereo_lab2.launch.py) |

## 单独验证双目定位

从仓库根目录进入 Lab 6。先编译并查看启动参数。这一步不会打开相机。

```bash
cd lab/lab6
source /opt/ros/humble/setup.bash
colcon build --packages-up-to my_package
source install/setup.bash
ros2 launch my_package stereo_only.launch.py --show-args
```

独立入口会启动左右相机、两路图像校正、两路 AprilTag 检测和一个 `cube_detector` 定位节点。它不启动机械臂驱动或抓取服务。相机默认使用 `/dev/video0` 和 `/dev/video2`，可用 `left_device` 和 `right_device` 修改。随包安装的 `ost_left.yaml`、`ost_right.yaml` 对应原实验的两台相机，换相机时用 `left_yaml` 和 `right_yaml` 指定各自的单目标定文件。

两份 AprilTag 参数文件需要按现场配置提供。默认从 `~/Desktop` 读取 `apriltag_left_params.yaml` 和 `apriltag_right_params.yaml`。两份文件的节点名分别为 `apriltag_left`、`apriltag_right`，同一张 ID 1 标签的 TF 子坐标系分别为 `tag_left`、`tag_right`。如文件位于其他目录，启动相机时可显式指定路径。

```bash
ros2 launch my_package stereo_only.launch.py \
  left_tag_params:=/path/to/apriltag_left_params.yaml \
  right_tag_params:=/path/to/apriltag_right_params.yaml
```

## 双目定位与抓取 Action

以下步骤使用 `lab6_pick_place`，从仓库根目录开始。该入口同时提供 `/pick_place_cube`，对接实验台上的 UFACTORY Lite 6 驱动 `xarm_ros2`。

## 1. 编译和检查接口

在已安装 ROS 2 Humble 的电脑上进入仓库根目录。可以在这个工作区编译，或者把 `src/lab6_pick_place` 复制进已有机器人工作区的 `src` 再编译。若单独编译，先加载已编译的 `xarm_ros2` 工作区。已有相机、AprilTag、`image_proc`、`cv_bridge` 和 TF 依赖沿用。

```bash
cd lab/lab6
source /opt/ros/humble/setup.bash
# 如果 xarm_ros2 已经装在另一个工作区，执行该工作区的 source install/setup.bash。
sudo apt install python3-numpy python3-scipy python3-yaml \
  ros-humble-rosidl-default-generators
colcon build --packages-select lab6_pick_place
source install/setup.bash
ros2 interface show lab6_pick_place/action/PickPlace
ros2 launch lab6_pick_place stereo_lab2.launch.py --show-args
```

`stereo_lab2.launch.py` 默认沿用原有的相机标定文件及 AprilTag YAML 路径。必要时用 `left_yaml:=...`、`right_yaml:=...`、`left_tag_params:=...`、`right_tag_params:=...` 覆盖。用 `left_device:=...` 和 `right_device:=...` 换设备。若机器已有同一套相机 launch，切换到这个 launch，避免两个进程同时占用同一设备。

## 2. 把你的 AprilTag 变换传进 launch，先看 dry run

输入的是 **AprilTag → 底座** 的变换，也就是 `T_base_from_tag`。`base_from_tag_xyz_m` 是 Tag 原点在底座系里的坐标，`base_from_tag_quat_xyzw` 旋转 Tag 的坐标轴到底座系。程序对每个观测执行 `p_base = R_base_from_tag @ p_tag + t_base_from_tag`。如果你手里保存的是底座在 Tag 系里的位姿，先把该刚体变换取逆。正反方向最快的核对方法是用这个变换算 Tag 原点 `(0,0,0)`，看输出是否与机械臂底座下 Tag 的实测位置一致。

按以下命令可在终端直接输入你的测量值。数组要带方括号，各项用逗号分隔。

```bash
read -rp 'AprilTag 到底座的平移 [x,y,z] (m): ' TAG_XYZ
read -rp 'AprilTag 到底座的四元数 [x,y,z,w]: ' TAG_QUAT
read -rp '示教得到的夹爪朝下 RPY [roll,pitch,yaw] (rad): ' TOOL_RPY
read -rp '检测点到抓取 TCP 的 Z 偏移 (m): ' GRASP_DZ
read -rp 'TCP 搬运的绝对 Z 高度 (m): ' TRAVEL_Z

ros2 launch lab6_pick_place stereo_lab2.launch.py \
  base_from_tag_xyz_m:="$TAG_XYZ" \
  base_from_tag_quat_xyzw:="$TAG_QUAT" \
  tcp_rpy_rad:="$TOOL_RPY" grasp_offset_z_m:="$GRASP_DZ" travel_z_m:="$TRAVEL_Z" \
  enable_motion:=false log_dir:="$HOME/lab6_pick_logs"
```

- **夹爪 RPY**从真机示教器或控制器反馈读取，使用已经确认的垂直抓取姿态和当前激活的 TCP。若示教器显示角度，乘 `π/180`。
- **Z 偏移**是 `z_tcp_grasp_in_base_m - z_detected_cube_in_base_m`。可先把方块放在已知点，记录双目观测换算后的 Z，再示教到合适的夹取高度并读 TCP Z。如果双目实际看到的是方块顶面或偏离中心的位置，取放点均须使用相同的检测参考点，否则放置验证会产生系统差。
- **搬运高度**是底座里绝对 `z`，要高于抓取和释放高度。真机从当前点先竖直抬升，再横向移动。

另一个终端进入工作区，执行 `source install/setup.bash`。把下面 `point` 改成你要放置的**方块检测参考点**，XYZ 用米。可以用 `tag_left`，也可以改成底座 frame 并填写底座坐标。下列仅为命令示例。

```bash
ros2 topic echo /stereo/cube_detection --once
ros2 action send_goal /pick_place_cube lab6_pick_place/action/PickPlace \
  '{use_latest_detection: true, dry_run: true, place_point: {header: {frame_id: tag_left}, point: {x: 0.12, y: 0.08, z: 0.02}}}' --feedback
```

`dry_run=true` 时会输出各阶段和预测 TCP 目标，驱动读数和实测误差为空。确认计算后的 `cube_xyz_base_m`、`place_xyz_base_m`、下降 Z 和横移 Z。若没有摄像头，可用 `start_stereo:=false`，这样只启动 Action；发送手动 `cube_pose` 并把 `use_latest_detection` 设为 `false`：

```bash
ros2 action send_goal /pick_place_cube lab6_pick_place/action/PickPlace \
  '{dry_run: true, cube_pose: {header: {frame_id: link_base}, pose: {position: {x: 0.25, y: 0.00, z: 0.05}, orientation: {w: 1.0}}}, place_point: {header: {frame_id: link_base}, point: {x: 0.25, y: 0.10, z: 0.05}}}' --feedback
```

原来的检测器只估计三维位置。自动检测 Goal 采用示教得到的 TCP 朝向。若手动 Goal 也有测得的方块四元数，可以开启 `align_cube_yaw: true`，用方块在底座 XY 平面里的朝向旋转示教 TCP 的抓取方向。夹爪仍按示教的下压方向抓取。

## 3. 接 Lite 6 真机

本包接 UFACTORY 原生 Lite 6 夹爪和 **Position 模式（mode 0）**。根据实验室的真机流程启动驱动，确认当前控制器坐标使用机械臂底座，激活的 TCP 与示教一致。如果同时运行有轨迹执行权限的控制器，先让它退出运动控制；本 Action 一次发一条绝对直线移动。示例驱动启动命令：

```bash
ros2 launch xarm_api lite6_driver.launch.py robot_ip:=你的机械臂IP
```

在不少 Humble 驱动配置里，原生 Lite 6 夹爪服务默认关闭。检查实际命名空间（示例是 `/ufactory`）：

```bash
ros2 service list -t | grep -E 'set_position|set_state|open_lite6_gripper|close_lite6_gripper'
ros2 topic list -t | grep robot_states
ros2 topic echo /ufactory/robot_states --once --qos-reliability best_effort
```

若原生夹爪服务缺失，在 UFACTORY 驱动的 `xarm_api/config/xarm_user_params.yaml` 中，把以下两个键合并进 `ufactory_driver -> ros__parameters -> services` 的现有设置，再按安装方式重新构建或重新加载驱动。启动后用上面的命令再查一遍。如果台架使用其他驱动版本，根键以该版本的 `xarm_params.yaml` 为准。

```yaml
ufactory_driver:
  ros__parameters:
    services:
      open_lite6_gripper: true
      close_lite6_gripper: true
```

启动真机前，先按实验台规程确认工具、方块、桌面、摆放区和整臂路径。我在 launch 中要求填写现场核对的 TCP 工作范围 `workspace_min_m` 和 `workspace_max_m`；程序用它检查起点与所有路点。工作范围约束覆盖 TCP，整臂和夹爪的碰撞检查由实验台操作规程确认。

```bash
read -rp 'TCP 工作范围最小 [x,y,z] (m): ' WORKSPACE_MIN
read -rp 'TCP 工作范围最大 [x,y,z] (m): ' WORKSPACE_MAX

ros2 launch lab6_pick_place stereo_lab2.launch.py \
  base_from_tag_xyz_m:="$TAG_XYZ" \
  base_from_tag_quat_xyzw:="$TAG_QUAT" \
  tcp_rpy_rad:="$TOOL_RPY" grasp_offset_z_m:="$GRASP_DZ" travel_z_m:="$TRAVEL_Z" \
  workspace_min_m:="$WORKSPACE_MIN" workspace_max_m:="$WORKSPACE_MAX" \
  arm_ns:=/ufactory enable_motion:=true verify_place:=true
```

停掉之前的 dry-run launch 后再运行这条命令。上述 Bash 变量若在另一个终端设置，需要在当前终端重新输入。确认示教的起始点在工作范围内和驱动反馈正常，使用第 2 节的相同 Goal 并把 `dry_run` 改为 `false`。自动抓取沿 `approaching → grasping → placing` 运行。每段移动均等控制器反馈到位再进行下一段；若 Action 收到取消或运动期间遇到错误，会请求控制器停止并记录是否确认。

## 4. 过程数据和结果

每个 Goal 单独生成 `~/lab6_pick_logs/pick_place_<goal_id>.jsonl`。建议用 Goal 返回的 `log_path` 定位文件。

| 事件 | 记录内容 |
|---|---|
| `goal`, `vision_input`, `targets` | 输入参数、原始左右像素和重投影误差、图像时间戳、Tag XYZ、变换后的底座 XYZ。 |
| `step_started`, `driver_request`, `driver_response` | 阶段、动作、目标 TCP 位姿、速度、驱动请求与返回码。 |
| `motion_sample`, `step_finished` | 当前关节角、TCP、TCP 偏移、目标跟踪位置和姿态误差。 |
| `placement_measurement`, `result` | 放置目标、撤离后重新观测的方块位置、视觉放置误差、成功状态。 |

```bash
LOG="$(ls -t "$HOME"/lab6_pick_logs/pick_place_*.jsonl | head -n1)"
cat "$LOG"
# 若有 jq，单独显示关键记录：
jq -c 'select(.event == "targets" or .event == "placement_measurement" or .event == "result")' "$LOG"
```

`final_pose_error_m` 是目标放置点与撤离后双目检测点的欧氏距离。`release_tcp_position_error_m` 和 `release_tcp_orientation_error_rad` 来自释放点的控制器反馈，单独反映跟踪情况。视觉验证开启时，重新获取三帧稳定、足够新的观测才判定放置，其位置误差需在 `placement_tolerance_m`（默认 `0.025` m）内。场景保持单个待抓的可识别方块。如果关闭验证，Action 可报告机械臂序列执行完成，`placement_verified` 仍为 `false`，视觉误差在 Action 为 `NaN`，JSONL 为 `null`。

## 参考

- [UFACTORY Humble 驱动支持的接口与配置](https://github.com/xArm-Developer/xarm_ros2/tree/humble/xarm_api)
- [UFACTORY MoveCartesian 消息](https://github.com/xArm-Developer/xarm_ros2/blob/humble/xarm_msgs/srv/MoveCartesian.srv)
- [UFACTORY RobotMsg 反馈字段](https://github.com/xArm-Developer/xarm_ros2/blob/humble/xarm_msgs/msg/RobotMsg.msg)
