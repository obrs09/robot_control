# Lab 7 比赛操作指南

**适用版本**　Lab7_Race_v2 · 吸盘版 · 含赛前桌面 AprilTag 记录功能  
**操作位置**　所有比赛命令都在主控 Ubuntu 的 `~/Lab7_Race_v2` 下执行。下文以这个解压位置为例。若目录不同，进入能同时看到 `run_lab7.py` 和 `my_course.yaml` 的那一层。

[赛前清单](#赛前清单) · [文件放置](#文件放置) · [网络和填写示例](#网络和填写示例) · [录制与比赛](#录制与比赛) · [路线与停车点](#路线与停车点) · [小车参数](#小车参数) · [工作站参数](#工作站参数) · [排查问题](#排查问题)

## 赛前清单

**在原版 `my_course.yaml` 里快速定位**　小车登录在第 11 行。A 站电脑和控制器在第 104、106 行，B 在第 108、110 行，C 在第 112、114 行。管口、堆放点和桌面 Tag 模式的共享值在第 68、72、81 行。修改过文件后，按字段名查找更可靠。

**先填 4 个电脑登录地址和 3 个机械臂 IP，再逐站确认相机、抓取高度与管口。** 当前包的这 7 个网络字段留空。仅测试小车时，只需提供小车登录地址并核对小车配置。赛前只录桌面 Tag 时，只需提供参与录制的工作站登录地址和标定配置。

| 要做的事 | 打开哪里 | 通过标准 |
|---|---|---|
| □ 填小车登录地址 | `my_course.yaml → mobile.ssh_host` | 主控能免交互登录车载电脑，或车载电脑就是主控，填 `local` |
| □ 填三台相机电脑 | `stations.a/b/c → ssh_host` | 每个账号能访问本站两台 USB 相机和对应标定文件 |
| □ 填三个控制器地址 | `stations.a/b/c → robot_ip` | 每台相机电脑能访问相应机械臂，三台控制器地址已核对且互不相同 |
| □ 核对车载相机 | `mobile.video_device / camera_yaml / base_from_camera` | 相机、分辨率、内参与安装位置匹配；小车从地面 X 朝出口摆正 |
| □ 核对桌面双目 | 各站的 `left_device / right_device`、`left_yaml / right_yaml` | 左右对应正确，三对相机各有自己的两份单目标定 |
| □ 核对桌面参考系 | 各站的 `tag_id / tag_size_m / base_from_tag_xyz_m / base_from_tag_quat_xyzw` | 记录时，桌面 Tag 放在与填值一致的位置和角度 |
| □ 逐站示教吸盘动作 | `grasp_tcp_z_m / chute_tcp_m / stack_base_m / observation_tcp_m` 等 | 已分别验证吸取、堆四层、从上往下取块、投递和避让，尤其检查 Z 高度 |
| □ 核对停车点和路线 | `my_route.yaml` 与 `maze_model/map_geometry.yaml` | 单车实跑时，三个停点的接料位置均对准对应管道下出口 |
| □ 记录桌面 Tag | `python3 run_lab7.py --record-tags` | 主控打印 `Saved table calibration`，三站一起录或分别完成 |
| □ 检查比赛配置 | `--race-v2 --prepare` | 三站各有一行 `table tags = saved`，没有使用旧站或错误相机的记录 |
| □ 开赛前复位 | 三站桌面、堆放区、小车、控制器 | 每站 4 块在识别区，堆放区为空，吸盘空载，机械臂不遮挡木块，小车接料区为空；单车测试后已回到 X |

> **最容易填错的两项**　① 用当前的分段路线时，修改 `stations.a.dock` 不会移动实车停点，需改 `my_route.yaml` 中到 `dock: a` 为止的路段。② Race V2 会把小车默认速度改为 0.22 m/s、0.90 rad/s，把机械臂平移速度改为 75 mm/s。要调比赛速度，请先看下文的覆盖顺序。

## 文件放置

### 主控电脑

把完整压缩包解压一次，保留目录结构。旧版已有实测配置时，先备份 `my_course.yaml`、`my_route.yaml`、自己的地图和 `calibration/`。升级时把实测值合入新模板，避免被空地址和示例坐标覆盖。

| 相对项目根目录的路径 | 用途 | 需要改吗 |
|---|---|---|
| `run_lab7.py` | 主入口。打包、通过 SSH 分发、编译、检查和协调任务 | 用命令行运行 |
| `run_base_only.py` | 只动车，按路线在各站停车再继续 | 不需要机械臂登录地址 |
| `check_course.py` | 本地检查路线、地图、数值和部分工作空间约束 | 不会连接设备 |
| `my_course.yaml` | 主配置。电脑、机械臂、相机、地图引用、吸盘和各站参数 | **必看** |
| `my_route.yaml` | 前进、转向、等待墙上 Tag、停车、终点 | **实车停车偏差优先看这里** |
| `race_profile.yaml` / `race_v2.yaml` | Race V1 / V2 的速度与策略覆盖 | 只调所用版本 |
| `maze_model/map_geometry.yaml` | 实际载入的墙、边界、起点、终点线和估计 Tag 位姿 | 地图变动才改 |
| `maze_model/maze.yaml` / `build_model.py` | 迷宫建模源数据与生成脚本 | 只改建模源文件不会自动改变比赛地图 |
| `maze_model/lab7_maze_plan.png` / `lab7_maze_3d.png` | 迷宫俯视图和三维示意图，均在 `maze_model/` | 对照场地 |
| `src/` | 三个 ROS 2 包及驱动、视觉、动作和导航代码 | 整体保留。日常配置用根目录 YAML，避免误改 `src/lab7_competition/config/field_route.yaml` 或 `course.yaml` |
| `calibration/table_tags.json` | 赛前录制生成的固定相机外参，主控自动分发 | 首次解压时没有，成功录制后保留 |
| `runs/one_click/<运行编号>/` | 每次启动产生的记录。实跑查看 `session.log`，内参副本在本次的 `calibration/a/`、`b/`、`c/` | 和根目录的外参文件分开 |
| `sim/`、`tests/`、`results/`、`gifs/` | 仿真、测试、历史结果、动画 | 不用复制到各工作站；历史结果里的 YAML 仅供复现 |

### 每台工作站和车载电脑

| 机器 | 放在哪里 | 内容 |
|---|---|---|
| A、B、C 每台相机电脑 | `~/Desktop/calibration/left/left.yaml` | 本站左相机内参 |
| A、B、C 每台相机电脑 | `~/Desktop/calibration/right/right.yaml` | 本站右相机内参 |
| A、B、C 每台相机电脑 | `~/Desktop/apriltag_left_params.yaml` 和 `~/Desktop/apriltag_right_params.yaml` | 可选的 Lab 2 桌面 Tag 检测参数。两份都没有时，用本站 YAML 的 ID 和尺寸 |
| 车载电脑 | `mobile.camera_yaml: auto` | 使用包内 `src/lab7_competition/config/mobile_camera_lab5.yaml`。换过相机或内参不同就指定实际文件 |
| 所有运行 ROS 的电脑 | `/opt/ros/humble/setup.bash` | 启动脚本加载 ROS 2 Humble。未设置 `ros_setup` 且存在 `~/Desktop/student/install/setup.bash` 时也会加载后者 |
| 各工作节点 | `~/.cache/lab7-oneclick/` | 主控自动部署和构建。无需手工复制整个工程，也不用逐台打开终端运行比赛程序 |
| 各工作节点 | `~/lab7_runs/oneclick/<运行编号>/` | 远端日志，如 `a-tags.log`、`a.log`、`base.log` |

这里的 `~` 属于**该机器实际 SSH 登录账号**。例如用 `student@station-b`，就查 B 站 student 的桌面。主控需有 Python 3、PyYAML 和 SSH；本地路线检查还需要 NumPy。工作节点需预装 ROS 2 Humble、colcon 和所需依赖。相机使用 v4l2_camera、image_proc、apriltag_ros，双目还使用 cv_bridge、OpenCV、NumPy、SciPy；车端使用 create_bringup，机械臂使用 xarm_api、xarm_msgs。自动部署不负责系统依赖安装。多机运行时要能互相发现 ROS 节点，并保持时钟同步。

### 两种内参放法，选一种即可

- **留在各站，推荐沿用现有 Lab 2 文件。** 保持 `left_yaml: auto` 和 `right_yaml: auto`。两边只有一份时会报错。两份都缺失时，一键启动检查会拒绝仅找到的内置示例。不能把 A 站内参直接当作 B/C 的标定。
- **由主控集中保存。** 把 6 份文件分别放到 `calibration/a/`、`calibration/b/`、`calibration/c/`，各含 `left.yaml` 和 `right.yaml`。在每个站的配置里分别写路径，例如 A 写 `left_yaml: calibration/a/left.yaml` 和 `right_yaml: calibration/a/right.yaml`。主控自动带到远端。车载文件同理可设为 `mobile.camera_yaml: calibration/mobile.yaml`，填写时在 `mobile` 下写 `camera_yaml`。
- 相对路径从 `my_course.yaml` 所在目录算起。绝对路径或 `~/...` 由对应设备电脑读取。当前相机以 1280 × 720 启动；桌面每份内参应为该相机的单目标定，投影矩阵 P 末列为零。录制外参后仍需保留内参。

## 网络和填写示例

在主控用你已经知道的相机电脑主机名或登录地址查信息。例如将下面的 `student@station-a` 换成真实账号和主机。首次连接先核对主机身份并完成登录设置，再验证免交互 SSH。脚本不会弹出密码输入框。

```bash
ssh student@station-a 'whoami && hostname -I && ls -l /dev/v4l/by-id/'
ssh -o BatchMode=yes -o StrictHostKeyChecking=yes student@station-a 'hostname'
```

若无 `/dev/v4l/by-id/`，可查 `ls -l /dev/video*`。同一相机可能有多个节点，需按实际图像核对左右。能在浏览器打开 `198.51.100.23:18333` 说明可以访问 Studio；在 **Settings → My Device → Device Info** 核对机械臂序列号和 IP。`.212`、`.202`、`.203` 都要核验设备归属。`ssh_host` 填电脑登录名，`robot_ip` 只填控制器 IP，均不加网页端口 `18333`。

**下面用演示地址说明缩进。只修改原文件中的对应字段，保留其他字段。** 主控本身承载某个角色时，该角色的 `ssh_host` 填 `"local"`。电脑地址用可登录的主机名或 IP。示例中的控制器地址不能直接用于实验。

```yaml
mobile:
  ssh_host: "student@rover"
arm_defaults:
  table_tag_mode: auto
stations:
  a:
    ssh_host: "student@station-a"
    robot_ip: "192.0.2.11"
    dock: [-2.42, -0.55, 0]
    left_device: /dev/video0
    right_device: /dev/video2
  b:
    ssh_host: "student@station-b"
    robot_ip: "192.0.2.12"
    dock: [-0.45, 3.01, 180]
  c:
    ssh_host: "student@station-c"
    robot_ip: "192.0.2.13"
    dock: [0.65, 1.93, 0]
```

`stations.a` 表示 `stations` 下一级的 `a`，不在文件中写带点的键。每层缩进两个空格，不用 Tab，同一层不要重复写相同键。若只有 A 的堆放点不同，就在 A 的 `robot_ip` 同级加 `stack_base_m`。没有这一行的 B、C 继续继承共享值。不同站即使机械臂型号相同，也要分别核对这些坐标。

### 覆盖顺序

| 参数 | 从高到低的读取顺序 |
|---|---|
| 登录地址 | 命令行 `--a / --b / --c / --base` 优先于该角色的 `ssh_host` |
| 小车 | `my_route.yaml → mobile`，所选 Race 文件的 `mobile`，`my_course.yaml → mobile` |
| 机械臂和相机 | `my_course.yaml → stations.a`，所选 Race 文件的 `stations.a`，Race 文件的 `arm_defaults`，`my_course.yaml → arm_defaults`。B/C 同理 |
| 地图 | `my_course.yaml → map` 中显式写出的项覆盖 `field_geometry` 文件的对应项。墙标实测位姿按单个 ID 覆盖估计值 |

## 录制与比赛

### ① 赛前录桌面 AprilTag

把每站的参考 Tag 放在已填写的基座位姿上，保证两台相机同时看见同一张 Tag。无需摆放木块。相机须相对机械臂底座固定；随手腕移动的相机无法在不同姿态下共用一份固定外参。

```bash
cd ~/Lab7_Race_v2
python3 run_lab7.py --record-tags --plan
python3 run_lab7.py --record-tags
```

第一条 Python 命令只列出工作站，第二条同时启动三站相机和 Tag 检测，录完自动退出。两条均不启动小车、机械臂或吸盘。若只有一张参考 Tag 或只需重录 B，可单独执行 `python3 run_lab7.py --record-tags b`，A/C 换成小写 `a` 或 `c`。

每站要在 2 秒内得到 8 组不同时间的双目结果，左右时间差不超过 100 ms，平移与转角波动限值为 5 mm 和 1.5°。相机采集超时为 60 秒，远端部署另计。**看到 `Saved table calibration` 才表示保存成功**。一起录制时，有一站失败，整次请求不更新旧文件；单站成功只替换该站。

录好后把 `my_course.yaml → arm_defaults → table_tag_mode` 设为 `saved`，并检查各站有没有覆盖。记录只保存相机相对基座的关系。木块仍须实时看见，墙上的导航 Tag 仍要保留。相机、支架或基座移动后必须重录；程序无法仅凭文件识别物理挪动。更换电脑、相机、左右设备、内参或参考 Tag 设置也可能触发校验失败。

### ② 比赛前做三类检查

```bash
python3 check_course.py race_v2.yaml --hardware
python3 run_lab7.py --race-v2 --plan
python3 run_lab7.py --race-v2 --prepare
```

| 命令 | 实际检查范围 | 不能证明的事项 |
|---|---|---|
| `check_course.py … --hardware` | 本地读取配置、路线、地图、停点、越线、部分工作空间约束，要求填写三个机械臂 IP | 不会尝试登录、实测机械臂可达性或确认管口 |
| `--plan` | 在主控检查要连接的角色和打包输入 | 不联网，不检查实机 |
| `--prepare` | SSH 分发、编译、读取内参、核对保存的外参及依赖；不启动运动 | 不测试实际画面、吸盘、控制器运动或小车定位 |

核对 A、B、C 都显示 `table tags = saved` 后，可移走桌面参考 Tag。若看到 `live`，该站仍在用实时 Tag。比赛前用最终配置执行一次 `--prepare`，改了代码、配置或外参后应再做一次，以便提前完成构建。

### ③ 先测小车，再执行正式命令

```bash
python3 check_course.py race_v2.yaml --base-only
python3 run_base_only.py --race-v2
```

第二条会让实车运动，只启动车端。每站停稳后额外等待 `base_test_dwell_s`，不启动机械臂、吸盘或桌面双目。确认车能在三站接住从管道下口落下的木块，核对终点越线，再将车放回起点。首次调试可先用普通版测试直角路线。

**正式比赛只执行选中版本的一条命令。** 先核对现场已具备实机运行条件，三站均已准备好木块。完整启动会自动初始化设备，条件满足后直接开始，不再等待第二次确认。主控终端要保持运行。

| 版本 | 全部设备 | 仅实车 |
|---|---|---|
| 普通版，原地转向 | `python3 run_lab7.py` | `python3 run_base_only.py` |
| Race V1，提高速度，保留直角 | `python3 run_lab7.py --race` | `python3 run_base_only.py --race` |
| **Race V2，斜角和 A 站动态切换** | **`python3 run_lab7.py --race-v2`** | `python3 run_base_only.py --race-v2` |

程序就绪后，小车和各站开始并行工作。V2 默认 A 站先叠块，车到并停稳后不再新叠一层。已吸住的块若还在允许改向的位置，就改投管口；若已开始下降叠放，先完成该层。A 随后投递桌上剩余木块，再从上往下取已堆的木块。B、C 默认先叠满。每站按配置完成四次投递后小车继续。

需要中断时，在主控按 `Ctrl+C` 请求停止并查看每个角色的 `STOPPED` 与 `confirmed`。如果没有停止确认，按实验室的现场停机流程核实设备状态。中断后不要直接按空桌初态重跑，先恢复木块、吸盘和小车位置。`table_tags.json` 不保存比赛中的堆叠进度。

## 路线与停车点

### 两个坐标系和量纲

| 数据 | 参考系和单位 |
|---|---|
| 起点、停车位、终点 | 地图 `[x, y, yaw]`，位置用米，朝向用度。X 标记处为 `[0, 0, 90]`，向上出发为 +Y，向右为 +X |
| 桌面 Tag、抓取、堆放、管口 | 每台机械臂自己的底座坐标，位置用米。TCP 指当前工具中心点，需与实际吸盘工具设置一致 |
| 姿态 | `tcp_rpy_rad` 用弧度。四元数始终按 `[qx, qy, qz, qw]` 排列。不要把 RPY 直接填进四元数 |
| 速度与时间 | 小车用 m/s、rad/s，机械臂用 mm/s，时间用秒。350 mm 写作 `0.35` m，不能写 `35` |

### my_route.yaml 的全部指令

| 字段 | 写法与含义 |
|---|---|
| `base_course` | 当前指向 `my_course.yaml`，提供硬件和地图 |
| `route` | 按先后顺序执行的列表。每个短横线下面只允许一条指令 |
| `forward_m` | 沿当前朝向前进正数米。`0.35` 即 35 cm。调短或调长会影响后续累计坐标 |
| `turn_deg` | 沿当前车头看，正值向左，负值向右。`90` 左转、`-90` 右转、`180` 掉头 |
| `wait_tag` | 停稳后等待一次指定墙标的新定位结果。`wait_tag: "3"` 默认必须成功，行驶中之前看到的帧不能代替 |
| `id`、`required`、`timeout_s` | `wait_tag` 内部选项。`id` 为已登记的墙标，`required` 默认 true，`timeout_s` 为这一处的超时秒数。可选点超时后继续，必选点超时则中止 |
| `dock` | 在当前累计位姿停稳并服务指定站，值为 `a`、`b` 或 `c`。三站各一次，写入顺序就是访问顺序 |
| `finish` | 末行必须为 `finish: true`。前面的移动指令要让车实际越过终点并留够距离 |

当前路线按文件读取。普通版和 V1 直接执行，V2 在允许的位置把部分直角改成斜线，保留等待点、掉头和停车目标。

| 路段 | 关键动作 | 计划到达位姿 |
|---|---|---|
| X → A | 必看 3，前进 1.25，左转；西行 1.72 后必看 4，再走 1.05；左转后走 0.84，可选等 6 最多 4 秒，再走 0.96；左转进支路 0.35 | `[-2.42, -0.55, 0]` |
| A → B | 掉头退出 0.35，经 1.80、2.77、1.76，到 B 支路后行驶 0.45 | `[-0.45, 3.01, 180]` |
| B → C | 掉头退出 0.45，沿主路走 1.08，进 C 支路 0.65 | `[0.65, 1.93, 0]` |
| C → 终点 | 掉头退出 0.65，转回起点方向，走 1.50 后再走 0.25。仅走 1.50 时车心仍在 y=0.43，终点线在 y=0.42 | `[0, 0.18, -90]` |

**调整例子**　若单车实测 A 要再往支路里走 2 cm，把 `dock: a` 前的 `0.35` 和掉头退出的 `0.35` 一起改成 `0.37`，可保持后续主路目标不变。改完重新检查墙体余量、管口对准和终点。只改 `chute_tcp_m` 会改变机械臂在桌面上方的投递位置，不能调整车的停点。

### 地图字段

| 字段 | 当前值或来源 | 作用 |
|---|---|---|
| `field_geometry` | `maze_model/map_geometry.yaml` | 提供 `map`、墙标估计位姿和仿真管口位置 |
| `visit_order` | `[a, b, c]` | 无分段路线时采用。当前由 `route` 内的 `dock` 决定 |
| `map.start` | `[0, 0, 90]` | 地图初始车心位姿 |
| `map.bounds`、`map.walls` | 几何文件 | 场地边界和各矩形墙都按 `[xmin, ymin, xmax, ymax]` 表示 |
| `map.wall_colors` | 几何文件 | 每段墙的显示色，与墙一一对应 |
| `map.finish_line` | `[[-0.252, 0.42], [0.252, 0.42]]` | 终点胶带两端坐标，需从正确方向穿过线段 |
| `map.finish` | `[0, 0.18, -90]` | 终点参考位姿，参与判定越线方向。当前实际终点按路线累计 |
| `map.finish_clearance_m` | `0.18` | 最终车心越过胶带后至少应留的垂直距离 |
| `map.resolution_m` | `0.03` | 栅格规划分辨率，手写路线不靠它指定行驶距离 |
| `map.clearance_m` | `0.235` | 路线检验用车心到障碍物的净距，包含车身半径与跟踪余量 |
| `nominal_tag_world_poses` | 几何文件中 1–6 号墙标 | 照片模型估计值，实测后用 `mobile.tag_world_poses` 逐个改正 |
| `walkable_inner_boundary_xy_m`、`tag_wall_centers` | 几何文件 | 边界轮廓及墙标建模记录。运行时避墙看 `walls`，定位看合并后的墙标位姿 |
| 几何文件的 `stations.A/B/C` | 示意图标和出入口地面投影 | `ip_from_sketch` 仅为手写记录。`estimated_ground_projection_of_inlet_m`、`estimated_ground_projection_of_outlet_m` 用于仿真，不能代替实机的吸盘坐标 |

## 小车参数

`my_course.yaml → mobile`。表中为普通版模板值，两个 Race 版本的改动列在后面。**填写**表示原值为空；**核对**表示文件有值但依赖现场；**按需**表示只有布置或策略改变时才需要调整。

| 字段 | 模板值 | 赛前 | 含义 |
|---|---|---|---|
| `ssh_host` | `""` | 填写 | 运行小车节点的电脑登录地址，例如 `student@rover`，主控就是车载电脑时填 `local`。 |
| `video_device` | `/dev/video0` | 核对 | 车载相机的 Linux 视频节点。在车载电脑上查。 |
| `camera_yaml` | `auto` | 核对 | 车载相机内参。`auto` 使用包内 Lab 5 文件，与桌面双目的自动查找规则不同。 |
| `base_test_dwell_s` | `2` | 按需 | 只动车时，每站完成停稳判定后额外等待几秒。正式比赛不使用。 |
| `odom_topic` | `/odom` | 核对 | 底盘里程计话题，提供速度和里程计位姿。 |
| `bumper_topic` | `/bumper` | 核对 | 小车碰撞开关话题，供避障节点读取。 |
| `cmd_vel_topic` | `/cmd_vel` | 核对 | 发送到底盘的最终速度话题，需与底盘驱动一致。 |
| `localization` | `odom_tags` | 核对 | `odom_tags` 用里程计加墙标纠偏。`odom_start` 只以初始里程计锚定起点。`tf` 读外部地图到车体的变换。当前路线含 `wait_tag`，需保留 `odom_tags`。 |
| `camera_frame` | `camera` | 核对 | 车载相机在 ROS TF 中的坐标系名称，要与墙标检测的父坐标系一致。 |
| `base_from_camera` | `7 项位姿，见原文件` | 核对 | 车载相机在车体坐标系中的位姿，顺序为 `[x,y,z,qx,qy,qz,qw]`。相机改装后须更新。 |
| `tag_world_poses` | `{}` | 核对 | 按墙标 ID 填地图中的 `[x,y,z,qx,qy,qz,qw]`。空字典会继承模型估计值。 |
| `tag_size_m` | `0.136` | 核对 | 车载相机识别的墙标实际边长，米。与桌面同名参数独立。 |
| `tag_wait_timeout_s` | `8` | 按需 | 每个 `wait_tag` 默认等待时间，单条指令的 `timeout_s` 可覆盖。 |
| `sim_tag_min_edge_px` | `40` | 按需 | 仿真判定墙标可见时要求的最短边像素数，不会调整实机检测器。 |
| `map_frame` | `map` | 按需 | 地图坐标系名称，外部 TF 定位时核对。 |
| `base_frame` | `base_link` | 按需 | 小车底盘坐标系名称，外部 TF 定位时核对。 |
| `max_linear_m_s` | `0.18` | 按需 | 小车线速度上限，米每秒。竞速文件会覆盖。 |
| `max_angular_rad_s` | `0.75` | 按需 | 小车角速度上限，弧度每秒。竞速文件会覆盖。 |
| `dock_xy_tol_m` | `0.018` | 核对 | 到站位置允许的平面误差，模板为 18 mm。公差过大会降低接料对准精度。 |
| `route_xy_tol_m` | `0.008` | 按需 | 普通路线中间点的平面到达公差，模板为 8 mm。 |
| `dock_yaw_tol_deg` | `4` | 按需 | 到站车头朝向允许误差，度。 |
| `stationary_s` | `0.45` | 按需 | 需要连续保持静止的时间，用于判断已停稳。 |
| `nav_timeout_s` | `180` | 按需 | 导航或停稳的超时限制。分段路线以当前步骤计时。 |
| `pick_timeout_s` | `100` | 按需 | 一次机械臂搬运动作的超时，含叠放或投递。 |
| `target_timeout_s` | `18` | 按需 | 等待新鲜稳定目标或确认原位已清空的时间上限。 |
| `receipt_timeout_s` | `8` | 按需 | `sensor` 模式中释放后等待接料计数增长的时间上限。 |
| `receipt_mode` | `dispatch` | 核对 | `dispatch` 按投递动作完成计数，不能确认是否落入车内。`sensor` 需要可用的实际接料计数器。 |
| `on_unconfirmed` | `stop` | 按需 | `sensor` 计数在线但未增加时，`stop` 中止；选 `continue` 且该站启用了预堆叠时，会保留未确认的堆并直接前往下一站。计数失联时仍中止。 |
| `receipt_topic` | `/lab7/received_total` | 按需 | `sensor` 模式读取的累计接料计数话题，消息类型为 `std_msgs/UInt32`，计数应单调增加。 |

墙标实测位姿按 ID 单独补充。下面仅展示现有模型中 3 号的格式，数据仍是估计值。默认 `{}` 会继承 6 张墙标，不代表完全关闭定位。

```yaml
mobile:
  tag_world_poses:
    "3": [-0.02124, 3.262, 0.155, 0.70711, 0.0, 0.0, 0.70711]
```

## 工作站参数

### 每个站的专用字段

`stations` 下的 `a`、`b`、`c` 分别对应三台工作站。下表中的 `a` 可换成 `b` 或 `c`。共享参数放在 `arm_defaults`，站内同名值优先于共享值。

| 字段 | 模板 | 用途 |
|---|---|---|
| `stations.a.ssh_host` | `""` | 必填。连接本站相机的 Ubuntu 电脑的登录地址，或本机 `local` |
| `stations.a.robot_ip` | `null` | 完整比赛必填。该站控制器的 IP，录制桌面 Tag 或只动车时可留空 |
| `stations.a.dock` | A `[-2.42,-0.55,0]`，B `[-0.45,3.01,180]`，C `[0.65,1.93,0]` | 没有分段路线时的目标车心位姿；当前路线下保留为参考和仿真基准 |

### 先分清三个位置

| 你要测的点 | 填在哪里 | 该记录什么 |
|---|---|---|
| 机械臂把木块松开的位置 | `chute_tcp_m` | 管道**上入口**处，工具释放瞬间的 TCP 三维坐标。管口可以在相机视野外 |
| 机械臂叠四个木块的位置 | `stack_base_m` | 空支撑面的中心和高度。Z 取没放木块时的支撑面高度，不能填第四块顶面 |
| 小车在管道下面接料的位置 | `my_route.yaml` 中对应的 `dock` 之前 | 管道**下出口**对准接料区时的车心位置和朝向。用单车测试修正 |

### 双目相机与桌面参考系

| 字段 | 模板值 | 赛前 | 含义 |
|---|---|---|---|
| `target_mode` | `stereo` | 核对 | `stereo` 根据实时双目识别木块。`taught` 依次使用预先示教的四个固定位置，仅适合摆放可重复时。 |
| `table_tag_mode` | `auto` | 核对 | `auto` 优先使用已录记录，缺站时回到实时识别；`saved` 要求已有记录；`live` 忽略记录。损坏或不匹配的记录在 auto 和 saved 下均报错。 |
| `left_device` | `/dev/video0` | 核对 | 本站左相机视频设备节点，需与左内参匹配。 |
| `right_device` | `/dev/video2` | 核对 | 本站右相机视频设备节点，需与右内参匹配。 |
| `left_yaml` | `auto` | 核对 | 左相机单目标定 YAML。`auto` 查本站桌面，或填主控相对路径、工作站绝对路径。 |
| `right_yaml` | `auto` | 核对 | 右相机单目标定 YAML，配合左侧使用。 |
| `left_tag_params` | `auto` | 核对 | 左侧桌面 Tag 检测配置。`auto` 查工作站文件；`course` 使用课程 YAML 中的值；也可指定文件。 |
| `right_tag_params` | `auto` | 核对 | 右侧检测配置，左右应对应同一标签族、ID 和物理尺寸。 |
| `tag_id` | `1` | 核对 | 桌面参考 Tag 的印刷编号。三站命名空间相互独立，允许在不同站使用相同编号。 |
| `tag_size_m` | `0.136` | 核对 | 桌面 Tag 边长，米。若加载了检测参数文件，检查其中匹配 ID 的 `tag.sizes` 或 `size` 是否与实物一致。 |
| `base_from_tag_xyz_m` | `[0.1818, 0.2365, -0.005]` | 实测 | 桌面参考 Tag 原点在本站机械臂底座坐标系中的 `[x,y,z]`，米。录制前就应确定。 |
| `base_from_tag_quat_xyzw` | `[0, 0, 0.99915, 0.04124]` | 实测 | 同一参考 Tag 在底座系中的朝向，单位四元数。印刷图案旋转后要重新确认。 |
| `pick_region_m` | `[0.125, -0.108, 0.268, 0.112]` | 实测 | 允许识别和抓取的桌面矩形 `[xmin,ymin,xmax,ymax]`。范围要覆盖四个起始木块，并留出堆放区。 |
| `slots_m` | `4 组坐标，见原文件` | 核对 | 四个初始目标点的 `[x,y,z]` 列表。供仿真和 taught 使用。即使使用 stereo，也会检查四点是否在抓取区内、是否避开堆放点。 |
| `max_reprojection_px` | `3` | 按需 | 把三维点投回左右图后，每侧允许的最大像素误差。超限的匹配会被丢弃。 |
| `stereo_height_tolerance_m` | `0.033` | 按需 | 双目重建顶面相对 `table_z_m + cube_height_m` 的允许偏差。即使用固定吸取高度也会影响识别。 |
| `dark_threshold` | `80` | 按需 | 深色物体分割阈值，范围 0–255。需看两侧不同照明下的分割效果。 |

### 高度、动作与堆叠

| 字段 | 模板值 | 赛前 | 含义 |
|---|---|---|---|
| `tcp_rpy_rad` | `[3.1416, 0, 1.5708]` | 核对 | 吸盘工具的滚转、俯仰、偏航角，单位为弧度，按实际安装姿态核对。 |
| `grasp_z_source` | `fixed` | 核对 | 原始桌面木块的抓取高度来源。可选 `fixed`、`cube_height`、`camera`，计算方法见下表。 |
| `grasp_tcp_z_m` | `0.0175` | 实测 | 固定模式下吸盘接触木块时的 TCP 高度，单位米。推荐按各站实际吸取高度单独记录。 |
| `table_z_m` | `-0.005` | 实测 | 机械臂底座坐标系中原始取块桌面的 Z。底座与桌面不等高时可能为负。 |
| `cube_height_m` | `0.025` | 实测 | 单块高度。影响视觉筛选、按高度抓取和每层堆叠。 |
| `press_m` | `0.003` | 核对 | 吸取时从木块顶面向下的压入量，按高度、相机高度和堆取时使用。 |
| `camera_z_bias_m` | `0` | 按需 | 仅相机高度模式，先把该偏差加到测得顶面 Z，再计算抓取高度。 |
| `max_cube_height_m` | `0.1` | 按需 | 相机高度模式允许顶面相对桌面的最大高度，拒绝异常深度。 |
| `travel_z_m` | `0.15` | 实测 | 横向移动时 TCP 所在的绝对 Z。需要高于管口、最高一层及相应接近点，并在工作空间内。 |
| `approach_dz_m` | `0.04` | 核对 | 抓取或释放目标上方的接近距离，为相对增量。 |
| `hold_s` | `3` | 按需 | 吸住并抬到移动高度后，开始横移前的保持时间。 |
| `gripper_settle_s` | `1.5` | 按需 | 真空吸盘开关指令后等待稳定的时间。当前流程用延时，不提供吸附成功的压力证明。 |
| `travel_speed_mm_s` | `40` | 核对 | 机械臂移动速度，毫米每秒。普通版为 40，两个竞速版为 75，站内可单独覆盖。 |
| `descent_speed_mm_s` | `15` | 核对 | 靠近目标时的下降速度，毫米每秒，与横移速度分开设置。 |
| `workspace_min_m` | `[-0.05, -0.15, -0.004]` | 实测 | 本站允许的 TCP 位置下界 `[xmin,ymin,zmin]`。这是坐标范围检查，无法验证所有路径上的障碍物。 |
| `workspace_max_m` | `[0.4, 0.42, 0.25]` | 实测 | 本站允许的 TCP 位置上界 `[xmax,ymax,zmax]`。要覆盖观察点、管口和四层取放点。 |
| `chute_tcp_m` | `[0.335, 0.01, 0.067]` | 实测 | 吸盘释放木块到管道上口时的绝对 `[x,y,z]`，用本站机械臂基座系。 |
| `stage_at_start` | `true` | 核对 | 任务启动后是否在车到之前先叠四块。关闭时还要检查 V2 的 `stage_until_docked`。 |
| `stack_base_m` | `[0.277, -0.066, -0.005]` | 实测 | 堆放区空支撑面中心的绝对 `[x,y,z]`。与管口分开，各层按单块高度累加。 |
| `stack_release_gap_m` | `0.002` | 核对 | 叠放时释放点比本层预计顶面高出的距离。应非负且小于木块高度。 |
| `observation_tcp_m` | `[0.31, 0.118, 0.15]` | 实测 | 机械臂避开相机视野的等待位置。Z 不低于 `travel_z_m`，并位于允许工作空间内。 |

**Z 轴怎样生效**　从原始桌面抓取时，先看 `grasp_z_source`。如果遇到“XY 对了但压得太低”，先确认当前模式和工具坐标，再改该模式真正读取的参数。

| 模式 | 原始桌面抓取的 TCP 高度 |
|---|---|
| `fixed` | 直接取 `grasp_tcp_z_m`，不会再减一次 `press_m`。此时调 `camera_z_bias_m` 不能改变下压高度 |
| `cube_height` | `table_z_m + cube_height_m − press_m` |
| `camera` | `视觉测得的顶面 Z + camera_z_bias_m − press_m`，顶面还须在允许高度内 |

从堆中取块另算。第 n 层的顶面为 `stack_base_m[2] + n × cube_height_m`，放下时再加 `stack_release_gap_m`，取回时减 `press_m`。模板按 25 mm 木块、支撑面 −5 mm、压入 3 mm 计算，第 4 层顶面为 95 mm，取回高度为 92 mm。这里是公式示例，需先确认各站实际数值。

### Race 文件和其他可选项

| 字段 | 普通版 | Race V1 | Race V2 | 实际作用 |
|---|---|---|---|---|
| `base_route` | 直接读 `my_route.yaml` | `my_route.yaml` | `my_route.yaml` | 两个竞速文件复用同一份指令 |
| `mobile.max_linear_m_s` | 0.18 | 0.22 | 0.22 | 直行速度上限 |
| `mobile.max_angular_rad_s` | 0.75 | 0.90 | 0.90 | 转向角速度上限 |
| `mobile.corner_cut_m` | 0 | 0 | 0.32 | 转角两边最多各截去多少米。只处理符合条件的相邻路段，按墙距自动减小；设 0 可保留 V2 动作策略并关闭切角 |
| `arm_defaults.travel_speed_mm_s` | 40 | 75 | 75 | 机械臂移动速度，下降速度另设 |
| `arm_defaults.park_between_drops` | true | false | false | 连续从堆中投递时，每块之后是否都回观察点。关闭时仍保留抬升动作，最后一块后回观察点 |
| `stations.a.stage_until_docked` | false | false | true | A 站在车到后切换到投递。需配合 `stage_at_start: true`。B、C 默认 false |

| 可选项 | 什么时候用 |
|---|---|
| `mobile.ros_setup`、`stations.a.ros_setup` | 额外 ROS 工作空间的 `setup.bash` 路径，可写一条或列表，按远端电脑路径填写。显式设置后不会再自动加载默认 student 工作空间 |
| `mobile.existing_mobile_sensors` | 默认为 false。仅在已有底盘、相机和定位输入整套运行时设 true，启动器会跳过整套移动传感器启动 |
| `mobile.tag_ids` | TF 名称不等于印刷数字时用，方向为 TF 名称 → 印刷 ID。`wait_tag` 要对应实际登记的 TF 名 |
| `--a`、`--b`、`--c`、`--base` | 本次临时替代 4 个电脑登录地址，例如 `--base student@rover`；不改控制器 IP |
| `--domain` | 本次使用的 ROS_DOMAIN_ID，默认读取主控环境，未设置时取 0。所有参与节点使用同一域，避免与其他队伍冲突 |
| `--ready-timeout`、`--run-timeout` | 默认分别为 150 秒和 1800 秒，控制全系统等待就绪和收到启动命令后的总时限 |
| `--project` | 从其他目录运行时，显式指向包含根目录 YAML 的工程路径 |

## 排查问题

| 现象或日志 | 先检查什么 |
|---|---|
| `Set --base` 或 `Set --a` | 车在 `mobile.ssh_host`，工作站在 `stations.a.ssh_host`。核对是否编辑了实际运行目录下的根配置 |
| `Permission denied`、`Host key verification failed` | 在主控用同一个账号测试 SSH，核对主机身份与密钥。不要填 Studio 网页地址 |
| `auto found only the bundled example` 或 `Incomplete Lab 2 pair` | 查看对应 SSH 用户桌面的两份内参是否同时存在。遇到 Tag 参数文件缺一份，补齐或将两个 `*_tag_params` 都设为 `course` |
| 录制提示 `waiting for both table tags` 或 `unstable table tag pose` | 核对两路设备、相机画面、同一标签的 ID 和尺寸、遮挡或晃动，再只重录有问题的站 |
| `Missing saved table calibration` 或 `Camera or tag settings changed` | 检查主控目录、对应站的文件、USB 和参考系。确认物理布置后重录；不要改 JSON 里的校验信息 |
| 已显示 `saved` 仍卡在 `fresh stereo cube` | 外参已就绪，系统还要看到实时木块。查看两侧视野、遮挡、`pick_region_m`、阈值、标定和多机时间 |
| 卡在 `fresh stationary odometry` 或 `arm feedback` | 分别检查里程计和车是否停稳，或机械臂控制器地址与驱动状态；跨电脑还要检查 ROS 域与时钟 |
| 等 3、4 号墙标超时 | 检查小车朝向、车载相机、墙标尺寸与地图位姿。录制桌面 Tag 无法替代墙标 |
| 投了四次，实际只收到三块 | 当前 `dispatch` 统计动作完成。核对出口、接料区和停点。只有可靠的 `sensor` 计数才能确认实际收到几块 |
| A 站改了 `stage_at_start: false` 后 V2 报错 | 同时在 `my_course.yaml → stations.a` 明确写 `stage_until_docked: false`，否则会继承 V2 的 true |

**最后核对**　`--prepare` 通过只代表部署与配置检查完成。照片地图、手抄 IP、Lab 6 高度和默认的管口位置没有经过本场地实机验证。保留最后一次成功的配置、外参和日志，正式比赛时只需在主控执行已验证版本的启动命令。

