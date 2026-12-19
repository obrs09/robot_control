# Lab 7 工作站相机标定与 YAML 配置

Windows 工程目录是 `E:\e\7730\lab\lab7\Lab7_Vacuum`。日常主要编辑根目录里的两个文件。**换相机、换机械臂或重新示教管口时，改 `my_course.yaml`。改小车走多远、转几度、在哪一站停车时，改 `my_route.yaml`。**

## 为什么要保留两个 YAML

| 文件 | 管什么 | 什么时候改 |
|---|---|---|
| `my_course.yaml` | 地图、三站机械臂 IP、相机文件路径、坐标变换、吸盘动作、堆叠点和管口 | 场地或硬件布置改变时 |
| `my_route.yaml` | 按顺序执行的行驶指令，以及小车沿途用来校准的 AprilTag | 比赛路线、路标位置或停车顺序改变时 |

`my_route.yaml` 开头的 `base_course: my_course.yaml` 会读取同目录的基础配置。两份文件都写了同一个 `mobile` 字段时，以路线文件里的值为准。例如基础文件写的是 `odom_start`，当前路线写的是 `odom_tags`，按这条路线启动就会用 AprilTag 校准。把这两个文件一同复制到三台工作站和小车控制电脑。

`my_course.yaml` 中的 `arm_defaults` 是三站共用值。`stations.a`、`stations.b`、`stations.c` 里的同名字段优先。例如，只在 `stations.b` 下填 `left_yaml`，就只改变 B 站左相机的文件路径。当前示例中 A 站 IP 为 `198.51.100.23`，B、C 为 `null`，实机使用前填各自的 IP。

## 每个工作台的相机文件放在哪里

### 沿用 Lab 2 的桌面目录

如果 A、B、C 各用一台 Ubuntu 电脑，每台电脑都可以使用下表中的路径。`~` 是**启动本站 ROS 节点的用户主目录**。三站共六台相机，每台使用自己的单目标定结果。A、B、C 的文件名可以相同。

| `my_course.yaml` 字段 | 默认值 | 程序在本站电脑查找的文件 |
|---|---|---|
| `left_yaml` | `auto` | `~/Desktop/calibration/left/left.yaml`，左相机内参 |
| `right_yaml` | `auto` | `~/Desktop/calibration/right/right.yaml`，右相机内参 |
| `left_tag_params` | `auto` | `~/Desktop/apriltag_left_params.yaml`，左相机的桌面 Tag 检测配置 |
| `right_tag_params` | `auto` | `~/Desktop/apriltag_right_params.yaml`，右相机的桌面 Tag 检测配置 |

**内参文件**使用 ROS 单目标定导出的 YAML，包含 `camera_matrix`、`distortion_coefficients`、`rectification_matrix` 和 `projection_matrix`。当前工作站启动分辨率为 1280 × 720。程序要求投影矩阵 `P` 最后一列全为零，带双目基线平移的投影矩阵会被拒绝。用相应相机和分辨率的标定结果直接替换文件即可。

**两侧均为 `auto` 时**，左右内参都在桌面上就使用桌面文件，只找到一份会报出缺少哪一份。两侧都找不到时，会加载包内的 `ost_left.yaml` 和 `ost_right.yaml`。因此，节点启动成功也有可能用的是 Lab 6 示例内参。实际加载路径的检查命令见文末。

**桌面 Tag 检测配置**也按左右成对查找。两份都找不到时，程序采用本站 `tag_id` 和 `tag_size_m`。如果已有 Lab 2 检测文件，程序会读其中的检测参数与对应 ID 的尺寸。如果想在 `my_course.yaml` 统一指定桌面 Tag，可以把 `left_tag_params`、`right_tag_params` 都设成 `course`。

### 统一放进 Lab 7 项目目录

如果想把六份内参随工程一起部署，按下表放置真实的标定文件。程序会按你在 YAML 中填写的路径读取它们。

| 工作台 | 左相机 | 右相机 |
|---|---|---|
| A | `calibration/a/left.yaml` | `calibration/a/right.yaml` |
| B | `calibration/b/left.yaml` | `calibration/b/right.yaml` |
| C | `calibration/c/left.yaml` | `calibration/c/right.yaml` |

上述路径从 `my_course.yaml` 所在的目录算起。例如 B 站左相机在 Windows 上对应 `E:\e\7730\lab\lab7\Lab7_Vacuum\calibration\b\left.yaml`。复制到 Ubuntu 时保留同样的相对目录。

下面演示 B 站。把相应字段合并进**已有的** `stations.b`，保留已填写的 IP、停车位和示教值。A、C 两站按各自目录填写。示例中的标签 ID 和尺寸要与本站实际打印件一致。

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
    tag_size_m: 0.136   # 标签黑色方框边长，单位米
```

## 相机内参、桌面 Tag 和赛道路标各填什么

| 对象 | 填写位置 | 实际含义 |
|---|---|---|
| 每台工作站相机 | `my_course.yaml` 中本站的 `left_yaml`、`right_yaml` | 两个镜头各自的成像标定。更换镜头或相机后核对对应文件 |
| 每站桌面上的固定 AprilTag | 本站的 `tag_id`、`tag_size_m`、`base_from_tag_xyz_m`、`base_from_tag_quat_xyzw` | 后两项表示**桌面 Tag 坐标系在本站机械臂底座系中的位姿**。平移用米，四元数顺序为 `[qx, qy, qz, qw]`。启动时让左右相机都能看到本站的同一张桌面 Tag，用它把木块位置换算到机械臂底座系 |
| 小车沿途看到的 AprilTag | `my_route.yaml → mobile.tag_world_poses` | 键是路标的 TF 子坐标系名，例如 `"1"`。值是它在赛道地图中的 `[x, y, z, qx, qy, qz, qw]`，位置用米，须与 `map.start` 使用同一地图坐标系 |
| 小车自身的相机 | `my_course.yaml → mobile.base_from_camera` | 相机在底盘坐标系中的位姿。车载相机内参默认来自包内 `mobile_camera_lab5.yaml`，更换内参时可在 `mobile_sensors.launch.py` 启动命令中指定 `camera_info_url` |

管口和堆叠点可以始终在相机盲区。工作站双目只需找到原取料区的木块。开赛后三站同时用真空吸盘把四块摞到各自的堆叠点，程序记录每块的编号和层高。小车停稳并且本站四块备齐后，机械臂按第 4、3、2、1 层依次取块投管。实机若在盲区内滑块，相机无法核实实际落点。

## `my_course.yaml` 常用字段速查

机械臂字段可以放在 `arm_defaults` 下作为共用值，也可以放在 `stations.a/b/c` 的对应站下面单独设置。

| 想改什么 | 字段 | 填写要点 |
|---|---|---|
| 地图、起点和终点线 | `map.bounds`、`map.walls`、`map.start`、`map.finish_line` | 边界和每面矩形墙用 `[xmin, ymin, xmax, ymax]` 米。起点用 `[x米, y米, 朝向度]`。终点线填两个端点 |
| 停靠位置与顺序 | `stations.a.dock` 等、`visit_order`、`map.finish` | 地图自动规划使用这些值。手写路线用指令累计停车位、用 `dock` 决定顺序。仿真仍可用原来的 `stations.*.dock` 固定滑槽的位置 |
| 连接哪台机械臂 | `stations.a.robot_ip` 等 | 使用对应工作台的实际 IP |
| **管口旁摞在哪里** | `stage_at_start`、`stack_base_m`、`cube_height_m` | 开场堆叠设为 `true`。堆叠点用本站底座系 `[x, y, z]` 米。XY 是整摞中心，**Z 是还没放木块时的空支撑面高度**。块高填单块实测厚度 |
| **管口在哪里松开吸盘** | `chute_tcp_m` | 填本站机械臂在管口上方释放时的**吸盘工具中心点（TCP）** `[x, y, z]`，单位米 |
| 从桌面抓木块时降多深 | `grasp_z_source`、`grasp_tcp_z_m`、`table_z_m`、`press_m`、`camera_z_bias_m` | 当前为 `fixed`，直接使用 `grasp_tcp_z_m`。若取桌面木块时下降过多，调高这个 Z。`cube_height` 模式用桌高 + 块高 − 下压量，`camera` 模式用视觉 Z 加偏置后减下压量 |
| 每一层的放置和再吸取高度 | `stack_release_gap_m`、`press_m` | 第 n 层顶面 Z = 空支撑面 Z + n × 块高。堆叠时加放置间隙，从栈顶再吸取时减下压量 |
| 搬运和观察 | `travel_z_m`、`approach_dz_m`、`observation_tcp_m`、`tcp_rpy_rad`、`workspace_min_m`、`workspace_max_m` | 搬运高度、接近距离、退回观察位和工作范围用米。吸盘姿态 RPY 用弧度 |
| 吸放速度和等待 | `travel_speed_mm_s`、`descent_speed_mm_s`、`hold_s`、`gripper_settle_s` | 速度用毫米/秒，时间用秒 |
| 找哪些木块 | `target_mode`、`pick_region_m`、`dark_threshold`、`max_reprojection_px`、`stereo_height_tolerance_m`、`slots_m` | 默认 `stereo` 用双目识别。取料区按底座系填 `[xmin, ymin, xmax, ymax]`。取料点固定时可选 `taught`，在 `slots_m` 填四个示教位置 |
| 小车速度和停车精度 | `mobile.max_linear_m_s`、`max_angular_rad_s`、`dock_xy_tol_m`、`dock_yaw_tol_deg`、`stationary_s` | 分别为线速度、角速度、停车位置容差、角度容差和停稳持续时间，均属于 `mobile` |
| 判断是否装完 | `mobile.receipt_mode`、`receipt_topic`、`receipt_timeout_s`、`on_unconfirmed` | 默认 `dispatch` 计已完成的吸放动作。`sensor` 使用车上的入料计数确认收货，超时处理可选 `stop` 或 `continue` |

## `my_route.yaml` 怎么写

下面是现有示例从起点到 A 站的一段。编辑时，B、C 的指令和终点段接在同一个 `route` 列表下面。正角度左转，负角度右转。

```yaml
base_course: my_course.yaml
route:
  - forward_m: 2.00
  - turn_deg: -90
  - forward_m: 0.12
  - turn_deg: 90
  - forward_m: 0.27
  - wait_tag: "1"
  - dock: a
```

- **行驶与转向**用 `forward_m` 填米数，用 `turn_deg` 填角度。每条指令占一行。
- **途中校准**由 `mobile.localization: odom_tags` 开启。车在运动中看到已登记的路标就可以校准，暂时看不到时继续使用轮速里程计。
- **必须在某处校准**时才加 `wait_tag`。车停稳后等待指定标签的一次新观测。当前 `mobile.tag_wait_timeout_s` 为 8 秒，等不到便结束本次运行。
- **停车等机械臂**用 `dock: a`、`dock: b`、`dock: c`，每站各写一次。本站装载流程完成后，小车执行下一行。越过终点线后，最后一行写 `finish: true`。

## 怎么确认实际读到了哪份配置

在 Ubuntu 工程目录运行下面的命令，可以看到路线逐段内容、算出的三个停车位、各站 IP 和从顶层到底层的吸取高度。加 `--hardware` 会额外检查是否填了三台机械臂的 IP。

```bash
cd ~/Lab7_Vacuum
python3 check_course.py my_route.yaml
python3 check_course.py my_route.yaml --hardware
```

**要核对 B 站左右相机实际加载的内参路径**，在 B 站电脑加载项目 ROS 环境后，以只观察相机的方式启动本站。A、C 站把 `station:=b` 改成对应站名。

```bash
ros2 launch lab7_competition competition.launch.py role:=station station:=b \
  config:="$PWD/my_route.yaml" start_driver:=false prepare_driver:=false enable_motion:=false
```

看启动日志里的 `Station b stereo calibration: left=..., right=...`，或在另一个已加载同一 ROS 环境的终端查询。若两个路径指向安装包 `lab7_competition` 的 `config/ost_left.yaml` 和 `config/ost_right.yaml`，就能确认本次加载的是包内备用文件。

```bash
ros2 param get /lab7/b/table_vision left_yaml
ros2 param get /lab7/b/table_vision right_yaml
```
