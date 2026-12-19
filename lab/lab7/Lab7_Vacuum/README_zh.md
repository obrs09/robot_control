# Lab 7 · 三站吸盘收集

在项目根目录打开 **`my_route.yaml`**，按行填写小车要走的距离、转角和停靠顺序。文件第一行有效配置 `base_course: my_course.yaml` 会载入同目录的地图、机械臂 IP、吸盘、管口和堆叠点。开赛后三台机械臂同时各摞四块，小车同时出发，停稳并等本站备齐后才开始投管。

## 怎么写行驶指令

下面是示例路线到 A 站的完整一段。在现有文件里直接改数值，保留 B、C 和终点各段。用空格缩进，每条指令一行。

```yaml
route:
  - forward_m: 2.00
  - turn_deg: -90
  - forward_m: 0.12
  - turn_deg: 90
  - forward_m: 0.27
  - wait_tag: "1"
  - dock: a
```

| 写法 | 小车动作 |
|---|---|
| `forward_m: 1.20` | 沿这一段前进 1.20 米，使用定位反馈控制到达距离。 |
| `turn_deg: 90`、`turn_deg: -90` | 分别为原地向左、向右转 90°。角度相对于上一段的计划朝向。 |
| `wait_tag: "1"` | 可选。小车停稳后，等待指定标签的新观测通过定位检查。默认超时 8 秒结束本次尝试。 |
| `dock: a` | 在当前累计位置和朝向停稳，等 A 站完成四块装载后执行下一行。B、C 同理。 |
| `finish: true` | 最后一行。在最后一站之后驶过实际终点线，再停稳结束。 |

起点和朝向在 `my_course.yaml → map.start`，格式为 `[x米, y米, 朝向度]`。程序从这个位姿累计距离和转角，算出每次停车的位置。按指令行驶时，站点顺序来自三个 `dock`。地图边界、墙和终点线用于核对路线，越墙会报出行驶指令编号。在仿真中，若原配置提供了 `stations.*.dock`，物理滑槽会固定在这些位置，可以检验手写路线是否真正对准车斗。

**途中校准**使用小车上的相机。将 `my_route.yaml → mobile.tag_world_poses` 中的示例换成实测值。每行的键是标签的 TF 子坐标系名，值是它在与起点相同的地图坐标系下的 `[x米, y米, z米, qx, qy, qz, qw]`。定位器在行驶过程中持续融合可见标签，暂时看不到时继续用轮速里程计。需要强制校准的位置再加 `wait_tag`。车载相机相对底盘的位姿在 `my_course.yaml → mobile.base_from_camera`。工作站桌面的 Tag 用于找木块，独立配置。

Windows 可用记事本，Ubuntu 可用 `nano my_route.yaml`。运行 `python3 check_course.py my_route.yaml` 可查看逐段动作、推算出的停车位、用于移动定位的 Tag 和各站 IP。显式传入 `my_course.yaml` 则使用原有地图自动规划模式。

## 先看结果

| 运行 | 收货 | 实测过线时间（仿真秒） | 罚时 | 结果 |
|---|---:|---:|---:|---|
| 手写距离、转角和三个 Tag 检查点，seed 7 | 4 + 4 + 4 | 597.00 | 0 | 12 件随车过线 |
| 自动规划，默认图，A → B → C，seed 7 | 4 + 4 + 4 | 565.60 | 0 | 12 件随车过线 |
| 修改两面墙，B → A → C，seed 19 | 4 + 4 + 4 | 587.95 | 0 | 12 件随车过线 |
| A 站顶层吸取落空，允许去其他站 | 0 + 4 + 4 | 484.95 | 120 | A 站栈顶状态未知，跳过该站余层。成绩 604.95 秒 |
| 吸盘落空，设置了缺件停机 | 0 | — | — | 首站等待收货超时，结束本次尝试 |
| 开场备料漏抓 | 0 | — | — | A 站仍在原取料点看到木块，本次尝试结束，三站均未投管 |
| 备料吸起后触发急停 | 0 | — | — | 本次尝试终止，没有发下一件或下一站指令 |

自动规划的默认地图开赛后 0.35 秒，三站同时发出第一次备料动作。最后一站在 136.05 秒完成四层堆叠。物理引擎中每站四块木块共用同一 XY，堆好后分层站立。全程共完成 12 次堆叠和 12 次管口投放，装车时每站按 4 → 3 → 2 → 1 拆垛，控制器在这一阶段没有读取相机。相同地图、种子和速度下，旧版直接装车为 482.75 秒，两次吸放的流程多用 82.85 秒。

手写路线回放在 `gifs/Lab7_Command_Route.gif`，地图标出三个 Tag，右侧显示当前行驶指令、校准检查点和装车数。路线和实测仿真记录在 `runs/command_route/`。屏蔽全部车载标签的记录在 `runs/route_no_tags/`，第一个指定检查点超时后结束，全程没有投管。

动图在 `gifs/`。`Lab7_Parallel_Staging.gif` 同时显示三台机械臂如何堆起四层。`Lab7_Blind_Unstack.gif` 显示单站拆垛，每块都标有记忆中的编号与吸取高度。两段堆叠回放用四种木色标明不同木块，近景机位仅供旁观。`Lab7_Stereo_Detection.gif` 显示取料时 A 站左右相机实际输入和阈值掩膜，灰色区模拟管口和堆叠区的盲区，每幅图上的同号圆圈代表一对匹配。其余三段分别展示全程、一次吸放和滑槽入车。默认图另用 seed 29、37、101 复测了不同初始摆放，三次均为 12/12。汇总见 `runs/staging_seed_checks.json`。五次正常运行均未记录底盘碰墙。过线时间取小车定位参考点跨过指定终点线段的时刻。过线后仍继续停到配置的终点位姿，日志中的总运行时间因此略长。裁判若以整车通过为准，将计时线沿赛道平移相应距离。

## 复现仿真

在解压得到的 `Lab7_Vacuum` 目录运行。测试环境为 Python 3.12、MuJoCo 3.3.7。使用自己的 Python 环境即可。

```bash
python -m pip install -r sim/requirements.txt
python check_course.py my_route.yaml
python sim/run.py --config my_route.yaml --seed 7 --out runs/my_run
python sim/replay.py --run runs/my_run --out gifs/my_run --overview-only
python -m unittest discover -s tests -v
```

Windows PowerShell 可执行相同命令。Linux 无桌面的机器有 EGL 驱动时可先运行 `export MUJOCO_GL=egl`。用下面的命令复现第二张地图。

```bash
python sim/run.py --config runs/alternate/course.yaml --seed 19 --out runs/my_alternate
```

仿真与 ROS 共用同一任务状态机、地图规划、底盘反馈控制、双目匹配和吸盘路点。双目输入来自 MuJoCo 实际渲染的左右图像，目标坐标经图像匹配与三角测量获得。工作站双目使用理想外参。手写路线的小车使用带尺度和转角漂移的轮速里程计，在已知标签的四角进入 Lab 5 标定的可视范围、正面朝向相机且墙体无遮挡时生成延迟 0.10 秒的几何 TF 观测。控制器使用与实车相同的位姿融合代码。车载 Tag 检测这部分没有逐像素识别，自动规划旧示例沿用仿真真值定位。六关节模型使用 Week 1 的 D-H 参数，关节伺服跟踪求解出的目标，吸盘与木块足够接近才会建立约束。释放后，重力和接触求解器决定木块是否滑入车斗。进入车斗并停留 0.30 秒才计数。这里用开口滑槽表示连接管。该模型省略真实气压、软吸盘变形、连杆碰撞、轮胎打滑和现场相机标定误差。仿真直接调用控制逻辑及 MuJoCo 适配器，未运行 Ubuntu 上的 ROS 2 通信栈或 Lite 6 厂商驱动。

## 按现场改配置

把配好的 `my_route.yaml` 和 `my_course.yaml` 放在三台站点电脑及小车控制电脑的同一项目目录。默认优先读取当前目录的 `my_route.yaml`，其次是 `my_course.yaml`，最后使用安装包的 `config/course.yaml`。旧文件可继续单独用于地图自动规划。要为旧配置打开备料，将新版示例里的 `stage_at_start`、`stack_base_m` 和 `stack_release_gap_m` 复制到 `arm_defaults` 并示教每站坐标。

| 要改的内容 | 配置位置 | 单位或含义 |
|---|---|---|
| 地图与墙 | `map.bounds`、`map.walls` | 米。每个矩形依次填 xmin、ymin、xmax、ymax。将车体不能穿过的固定设备占地也画入地图。 |
| 出发、停靠、终点 | `map.start`、`stations.a.dock` 等、`map.finish` | [x, y, yaw_deg]。地图 x 轴为 0°，逆时针为正。停车位取车斗实际能接住物体时的**底盘参考点**，同时记录朝向。 |
| 终点线、访问次序 | `map.finish_line`、`visit_order` | 填线段两个端点。把终点位姿设在线的另一侧。 |
| 小车尺寸、速度和定位 | `map.clearance_m`、`map.resolution_m`、`mobile` | clearance 为车体外接半径加跟踪余量。规划使用膨胀墙，转角跟踪可用其中 1 cm 余量。 |
| 三台机械臂 IP | `stations.a.robot_ip` 等 | A 预填上次 Lab 6 的 198.51.100.23。B、C 留空，填各站实际 IP。 |
| 工作站相机 | `left_device`、`right_device`、`left_yaml`、`right_yaml` | 每站电脑本地的设备名及**单目**内参。示例按 Lab 2 使用 1280 × 720、YUYV 和 30 Hz。 |
| 工作站 AprilTag | `left_tag_params`、`right_tag_params`、`tag_id`、`tag_size_m` | 左右相机观察同一张固定桌面 Tag，标签尺寸以米计。每台站点电脑能复用各自 Lab 2 的参数文件。 |
| 桌面到机械臂 | `base_from_tag_xyz_m`、`base_from_tag_quat_xyzw`、`tcp_rpy_rad`、`workspace_min_m/max_m` | Tag 到机械臂底座的平移和旋转，四元数为 xyzw。工具 RPY 为弧度，工作范围为米。 |
| 吸取高度 | `grasp_z_source`、`grasp_tcp_z_m`、`table_z_m`、`press_m` | 默认 fixed，沿用 Lab 6 的 0.0175 m。cube_height 模式取“桌高 + 块高 − 下压量”。camera 模式对视觉高度检查范围后减下压量。 |
| 盲区堆叠点 | `stage_at_start`、`stack_base_m` | 默认开启。填一个 [x, y, z]，单位米，机械臂底座系。XY 是四块共用的堆叠中心，Z 是旁边**空支撑面的高度**。初始堆叠处留空并能稳稳承托四块。每站可单独覆盖。 |
| 木块与层高 | `cube_height_m`、`press_m`、`stack_release_gap_m` | 填四块相同尺寸木块的实测高度、吸盘下压量和放块间隙，单位米。第 n 层的上表面 Z = 支撑面 Z + n × 木块高度。取块时减下压量，放块时加间隙。 |
| 管口投料与观察位 | `chute_tcp_m`、`travel_z_m`、`approach_dz_m`、`observation_tcp_m` | 每站分别示教释放时的**绝对 TCP XYZ**。观察位至少在搬运高度，并使四个抓取点在双目视野内。调整吸取 Z 不会改变管口 Z。 |
| 视觉抓取范围 | `pick_region_m`、`dark_threshold`、`max_reprojection_px`、`stereo_height_tolerance_m` | 新版检测器提取浅色桌面上的深色连通域。默认灰度阈值 80、每侧最大重投影误差 3 px。每站四件可在范围内移动，连续三对新图像稳定后抓取。 |
| 已知抓取位 | `target_mode: taught`、`slots_m` | 物体总在固定位置时，可示教四个底座系点。默认 stereo 模式只用这些坐标布置仿真物体，实际抓取用双目输出。 |
| 仿真夹具几何 | 可选 `sim_chute_start_base_m`、`sim_chute_end_base_m`、`sim_dock_in_arm_xy_m` | 滑槽起终点为机械臂底座系三维坐标，停靠中心在同一系中给 XY。可独立改动实际滑槽和命令释放点，检验失配。 |

`arm_defaults` 供三站共用，任意一站下写同名键即可覆盖。下列片段展示单站覆盖方式，数值仅作格式示例。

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

两侧内参设为 `auto` 时，程序在**启动工作站的电脑**上找 `~/Desktop/calibration/left/left.yaml` 和 `~/Desktop/calibration/right/right.yaml`。两份都缺失时使用包内 Lab 6 的 `ost_left.yaml` 和 `ost_right.yaml`。只找到一侧时会指出缺哪份。每台物理相机应使用自己的标定。已知文件位置时可直接填绝对路径或相对 `my_course.yaml` 的路径。旧配置中显式指定的文件名继续生效。

AprilTag 文件同样按对寻找 `~/Desktop/apriltag_left_params.yaml` 和 `~/Desktop/apriltag_right_params.yaml`。两份都缺失时，Lab 7 使用本站的 `tag_id` 和 `tag_size_m`。若要始终使用这两个数，可将 `left_tag_params` 与 `right_tag_params` 都设为 `course`。使用外部文件时，节点读取其中的检测器调参和对应 ID 的实测尺寸，为同一张桌面 Tag 分别发布如 `a_tag_left`、`a_tag_right` 的 TF。启动时先让左右相机都看到该 Tag。

```bash
python check_course.py my_route.yaml --hardware
python sim/run.py --config my_route.yaml --seed 7 --out runs/my_layout
```

手写路线示例使用 `odom_tags`，原地图示例使用 `odom_start`。两种方式都把第一笔里程计锚定到起点。车载传感器启动文件沿用 Lab 5 的相机标定和标签参数。默认使用印刷 ID 的数字作为 TF 名。若 TF 名为 `dock_a` 且印刷 ID 为 17，可在 `mobile` 下填 `tag_ids: {dock_a: 17}`。标签大小填 `mobile.tag_size_m`，指黑色方框的实测边长。已有全局定位器的地图模式可选 `tf` 读取 `map → base_link`。

## Ubuntu / ROS 2 Humble 上启动

每台机器解压到主目录。同一 ROS_DOMAIN_ID、可互相发现、时钟同步。沿用课程的 Create 2 驱动、相机驱动和 xArm ROS 2 Humble 工作空间。在每台机器编译一次。以下 `~/Desktop/student` 是 Lab 6 记录的路径，按机器替换。

```bash
cd ~/Lab7_Vacuum
source /opt/ros/humble/setup.bash
source ~/Desktop/student/install/setup.bash
colcon build --symlink-install --base-paths src
source install/setup.bash
```

在各个新终端 source 上述环境，再进入 `~/Lab7_Vacuum`。以下命令使用同一份路线及硬件配置。

如要先复现新版 Lab 6 的单块识别，在桌上放一块，用以下两条命令分别在两个终端启动相机和查看检测。默认的 `detector_package:=lab6_pick_place` 会发布动作服务器使用的 `CubeDetection`。换成自定义包时，其 `stereo_cube_world_manual` 也需要发布该消息。

```bash
ros2 launch lab6_pick_place lab6_all.launch.py start_driver:=false start_fk:=false enable_motion:=false
ros2 topic echo /stereo/cube_detection --once
```

1. 三台工作站分别启动各自的节点。下面是 A 站，将另两台的 `station:=a` 分别换成 `b`、`c`。

   ```bash
   ros2 launch lab7_competition competition.launch.py role:=station station:=a config:="$PWD/my_route.yaml" enable_motion:=true
   ```

   启动会连接该站 IP、启用伺服并设置位置模式。控制器报错时退出准备步骤。按实验室流程处理后再启动。若驱动已在正确命名空间运行，附加 `start_driver:=false`。若已手动使能，可附加 `prepare_driver:=false`。若相机和 Tag 节点已按下面的话题名提供，附加 `start_cameras:=false`。先只看相机可加 `start_driver:=false enable_motion:=false`。每站工作开始前，让机械臂停在能看到桌上四件物体的位置。

2. 小车在一个终端启动 Create 2、USB 相机和 AprilTag 检测。若底盘已启动，加 `start_base:=false`。若 `/camera/image_raw` 和 `/camera/camera_info` 已由其它驱动发布，加 `start_camera:=false`。已有完整的 Lab 5 车载感知和底盘时可以直接启动比赛控制器。更换相机时用 `camera_info_url` 指向实际内参。旧 Lab 4/5 速度仲裁进程退出后由 Lab 7 仲裁器发布最终速度。

   ```bash
   ros2 launch lab7_competition mobile_sensors.launch.py config:="$PWD/my_route.yaml"
   ```

   另一终端启动比赛控制器。

   ```bash
   ros2 launch lab7_competition competition.launch.py role:=base config:="$PWD/my_route.yaml" enable_motion:=true
   ```

   ```bash
   ros2 action list -t
   ros2 topic echo /lab7/a/table_objects --once
   ros2 service call /lab7/start std_srvs/srv/Trigger '{}'
   ros2 topic echo /lab7/status
   ```

3. 发出 `/lab7/start` 后，小车行驶，三站同时从原取料区吸块并盲放到指定堆叠点。双目模式在机械臂退回后，用三对新图确认木块已离开原取料点。每站记录木块编号、原取料坐标、层号、栈顶坐标、放置及再吸取的 TCP。选用 `taught` 时按示教原位及动作完成状态推进。小车停稳、本站四块都已登记后，直接读取栈顶记忆，从上往下投入管口。动作、观测与计数记录在 `~/lab7_runs/`。软件停止本次运行可调用 `ros2 service call /lab7/stop std_srvs/srv/Trigger '{}'`。实体急停沿用工作站原有设施。ROS 控制器监听各站停止状态与 `/lab7/estop`。急停后本趟终止。下一次合法尝试重新启动比赛节点、把车摆回起点，并重新确认站点就绪。

| 接口 | 用途 |
|---|---|
| `/lab7/a/table_objects`，`geometry_msgs/msg/PoseArray` | A 站稳定性筛选前的所有可匹配点，位置在 `a_base` 下，以米表示。 |
| `/lab7/a/stage_cube`、`/lab7/a/staging_enabled` | 备料动作使用独立心跳，只接受本站取料区到同一堆叠点下一层的目标。 |
| `/lab7/a/pick_place_cube` | 兼容原 `lab6_pick_place/action/PickPlace` 类型。开场堆叠模式只接受记录中的栈顶和本站管口。运动全程需要停车心跳。 |
| `/lab7/a/ufactory/set_vacuum_gripper` | 原版吸盘服务。保持 `wait=False`，通过完成的驱动调用确认指令执行。 |
| `/lab7/a/docked`，`/lab7/drive_enabled` | 工作站装货授权与小车行驶授权。心跳过期时停止相应动作。 |
| `/lab7/received_total`，`std_msgs/msg/UInt32` | 可选的入车累计计数。从空车计数起，持续发布基线和新值（建议 5 Hz 以上）。 |

## 实车如何认定收到货

管口和堆叠点都在双目盲区。实际堆叠位置由示教坐标、杯体下压量和木块厚度决定。原取料点清空及驱动动作完成可以记录，堆叠处滑移或倾倒无法用这对相机核实。开赛前按实际木块厚度和支撑面复核坐标。更换机械臂或支撑面时，单独修改该站配置。中断后开始新一趟前清空堆叠点、复位木块并重启比赛及站点节点，使物理堆叠与内存一致。

这套 Lab 6 吸盘沿用无压力确认的工作方式。默认 `receipt_mode: dispatch` 按一次完整的拆垛及投管动作更新栈顶，实车实际收货数由裁判清点。已接收件数需要车上独立传感器。

有入车传感器时，将 `receipt_mode` 改为 `sensor`，把传感器的累计计数接到 `receipt_topic`。也可以启用包内的视觉计数节点。让车载接料相机看着固定、对比清晰的窄入口，在 `mobile` 中添加下面的配置。将 ROI 调到**车上入口**并现场验证每个木块只触发一次。节点需要连续看到“清空 → 被遮挡 → 再次清空”才加一。ROI 的坐标均为像素，下面数值仅为示例。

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

在 sensor 模式下，从每件动作开始前的计数基线等待新证据，即使木块在机械臂退回期间已到车也能认出。收货超时，`on_unconfirmed: stop` 结束本趟。设为 `continue` 时，若动作完成、计数器在线但未收到此件，控制器保留本栈未确认的记忆并转往下一站。顶层可能还在原位，当前站不会继续向下一层下降。每件缺件计 30 秒。视觉目标丢失、底盘移位、控制器错误或急停都会终止当前尝试。车上计数只测入车。比赛期间若有物体从车上掉出，最终以裁判清点为准。仿真另外核对过线时和结束时的实际在车物体。

## 合并来源与实测边界

- `src.zip` 提供 Week 1 的 `lab6_fk`。实际实现按度接受关节角、按度返回姿态。保留了该行为，并改正与实际不一致的单位注释。单元测试复现了你那组 51.7° 等六个输入的实验输出。
- `lab6_final/pick_place_server`、`grasp_geometry.py` 和 `lab6_all.launch.py` 提供最终吸盘动作、固定高度、保持时间和标定。Lab 7 在原动作服务器中添加按站命名、停车心跳、独立管口 TCP 和退回观察位。保留单站 Lab 6 兼容启动入口。
- `code_update` 中两个启动文件提供 Lab 2 工作站的相机和 AprilTag 配置，安装路径通过 ROS 包名查找。`stereo_cube_world_manual.py` 的连通域筛选和标定几何由 Lab 6、Lab 7 共用。单块入口按像素面积乘填充率取第一名，调试图显示 Canny/Hough 边线。比赛入口保留所有候选，去除大空洞标记，用工作区、桌面高度、重投影和一对一匹配定位四件物体。
- Lab 5 的六区红外避障、速度优先级、失效停车和 Tag/里程计变换保留。单次左转演示替换为可配置的地图规划及三站任务状态机。
- 六次仿真的 `result.json`、`events.json`、`arm_steps.json`、`course.yaml` 与 `trace.npz` 均在 `runs/`。GIF 只读取保存的轨迹重新渲染。仿真使用虚拟车斗收货计数。`physical_stacks_before_loading` 记录各站拆垛前四个实际刚体的三维中心，仅用于验收。`events.json` 的 `staged` 和 `unstacked` 记录堆入、取出的逻辑编号与高度。车载 ROI 节点仅做了消抖逻辑测试。Linux ROS 图、三台 IP、实机标定及急停硬件链需在实验室核验。

厂商驱动的启动参数与服务开关可对照官方 Humble 源码。[驱动启动文件](https://github.com/xArm-Developer/xarm_ros2/blob/humble/xarm_api/launch/_robot_driver.launch.py) · [服务配置](https://github.com/xArm-Developer/xarm_ros2/blob/humble/xarm_api/config/xarm_params.yaml)
