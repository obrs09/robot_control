# Lab 5 实验记录

在 ROS 2 Humble 工作站构建并加载 my_package 后运行。每次启动都会在
`~/lab5_runs/` 创建唯一目录；用 `output_dir:=/absolute/path` 可改位置。
默认相机已发布 /camera/image_raw 和 /camera/camera_info。相机插在本机时可传
`start_camera:=true`；已有校正和双标签检测节点时传 `start_perception:=false`。

~~~bash
ros2 launch my_package lab5_part2.launch.py experiment:=part21 trial_label:=origin
ros2 launch my_package lab5_part2.launch.py experiment:=part22 target_yaw_deg:=20.0 trial_label:=left20
ros2 launch my_package lab5_part2.launch.py experiment:=maze
~~~

2.2 默认自动控制和记录。先启动底盘驱动和相机，确认 /odom、/bumper 和 Tag 1 可用，并关闭其他向 /cmd_vel 发指令的系统。每次从同一个地面起点、同一朝向出发，运行其中一条：

~~~bash
ros2 launch my_package lab5_part2.launch.py experiment:=part22 target_x:=0.20 target_y:=0.0 target_yaw_deg:=0.0 trial_label:=straight0
ros2 launch my_package lab5_part2.launch.py experiment:=part22 target_x:=0.20 target_y:=0.0 target_yaw_deg:=20.0 trial_label:=left20
ros2 launch my_package lab5_part2.launch.py experiment:=part22 target_x:=0.20 target_y:=0.0 target_yaw_deg:=-20.0 trial_label:=right20
~~~

控制器使用暂定外参和 Tag 1 视觉位姿接近目标，再调整车头。视觉位置误差在 2.5 cm 内、航向误差在 3° 内，且新鲜里程计显示车已停稳，持续 0.5 秒后写入 goal_reached 并退出。缺视觉、里程计、避障心跳或遇障时停车等待。90 秒超时（trial_timeout_s 可调）会保存 goal_timeout；Ctrl+C 提前结束也会汇总。本轮退出后把车放回起点再运行下一轮。用地面标记独立检查停车点，当前外参和标签摆位假设会影响物理终点。
自动 2.2 总是记录。手动摆位记录可传 allow_motion:=false，再用 Ctrl+C 结束。2.1 保持手动静态记录。

**测试区定位**使用相机到 Tag 1 的 /tf，复用 config/lab5_vision.yaml 中的
robot_camera_pose，计算 world_tag × inverse(camera_tag) × inverse(robot_camera)。
默认世界原点为测试起点，Tag 1 在正前方 1 m、高 0.08 m，竖直朝向起点。
现场测量不同时传入七个浮点数，例如
`test_tag_pose:="[1.0,0.0,0.08,0.5,-0.5,-0.5,0.5]"`。
顺序为米制 x,y,z 和四元数 qx,qy,qz,qw。自动 2.2 同时将平面位姿发布到 /lab5/part22/pose。
自动 2.2 记录控制状态和来源；手动测试的 control、source 和 state 栏为空，底盘若发布 /odom 和 /cmd_vel 则照常记录。

**迷宫模式**复用原来的双标签视觉估计、控制器和速度仲裁；运动许可仍由原配置决定。
每个路段保存两个标签的实时视觉结果、目标、控制器采用的位姿和来源、速度输入及输出。
无须另开记录器。已有运行中的导航系统可单独附加记录器：
`ros2 run my_package lab5_recorder --ros-args -p experiment:=maze`。
迷宫控制器宣布 COMPLETE 时自动封存该轮记录，提前 Ctrl+C 也会汇总。
如需停用附带记录器，传 `record_data:=false`。

**输出**
- run.json 保存本轮参考位姿、相机和地图配置、采样率及试验标记。
- samples.csv 为 10 Hz 快照，一行中各信号可有不同时间戳。raw1/2 是相机系标签原始
  TF，tag1/2 是由标签得到的机器人世界位姿，control 是控制器采用的位姿，
  odom 是独立里程计坐标系（见 odom_frame）。goal 是试验参考或当前迷宫目标。
  各速度的 v 为 m/s，w 为 rad/s。速度和无消息头信号按接收时刻记录；
  位姿、里程计和 TF 按源时间戳记录。检查 stamp_ns 区分重复采到的同一帧。
- 视觉过期后对应数值留空。vision_status 表示所需标签是否有新鲜估计；
  迷宫中即使视觉话题有数据，控制器也可能拒绝跳变并继续用 ODOM，查看 source。
  missing_vision_s 是需要标签却无新鲜位姿的累计采样时长，含首次识别前的等待。
- trials.csv 为本轮汇总；final 列取最后一次采样，若该时刻没有新鲜数据则留空。
  位置误差为平面欧氏距离，航向误差为目标减当前、折回到 [-180°,180°)。
  RMS 为整段有视觉观测且有目标的采样相对于当时目标的 RMS，运动过程也计入。
  measured_x_m、measured_y_m、measured_yaw_deg 留给独立尺量值。

## Part 2.1 高度约束联合标定（也供同一测试区的 2.2 使用）

A 取为机器人在起点时的参考点，+x 朝起步方向，+y 向左，逆时针为正角。
Tag 1 保持竖直正立，图案上边朝上，默认标签 +y 向上、+z 朝纸外。Tag 中心离地
0.17 m，机器人参考点离地 0.09 m，所以地图中标签 z 固定为 0.08 m。
标签大约在前方 1 m，选位以在相机中看清整张标签为准。标签水平位置、朝向和相机
的全部安装参数由数据拟合。整个过程中相机、标签安装和内参保持一致。

在工作站安装本包及其 python3-scipy 依赖，colcon build 后 source 工作空间。
相机已启动时，在第一个终端只启动图像校正和标签检测：
~~~bash
ros2 launch my_package lab5_part2.launch.py experiment:=part21 record_data:=false
~~~
若工作站也负责启动相机，可追加 start_camera:=true 和实际 camera_device / camera_info_url。
如果已经有能输出 camera → 1 的检测管线，则直接用现有管线。

第二个终端加载 ROS 和同一工作空间后：
~~~bash
CALDIR="$HOME/lab5_runs/joint_$(date +%Y%m%d_%H%M%S)"
ros2 run my_package lab5_joint_calibration --output "$CALDIR"
~~~

按终端给出的 (x 米,y 米,yaw 度)，用地面标记、卷尺和角度尺摆车。距离从 A 到机器人
参考点的地面投影。每轮车完全停稳再回车，采完提示 Saved pose 后才移动。
精确摆在指定标记上可直接回车；有偏差时输入实际测得的三个数，例如 0.10 0.11 -7。
程序自动订阅 /tf，采 20 帧新的 camera → Tag 1；若 12 秒未采足会提示重新采该摆位。
前 8 个摆位拟合，最后 2 个仅验证。q 中止，可在 samples.csv 查看已完成摆位。
在 errors.csv 查看未参与拟合的 holdout 平面/角度误差；result.yaml 含两个矩阵和
可直接加载的七元位姿。停止第一个终端后，在第二个终端运行：
~~~bash
ros2 launch my_package lab5_part2.launch.py experiment:=part21 test_calibration:="$CALDIR/result.yaml"
~~~
2.2 任一原有命令也可追加同一 test_calibration 参数；新终端须重新设置 CALDIR。
文件中的两套变换共同生效，并记录在该轮 run.json。仅适用于相机安装、A 和 Tag 1
摆放一致的测试区。移动 A 或标签之后需要重新确定地图。

## Part 2.4 迷宫建图：固定 2.1 外参，重新测两张标签

将完成 2.1 标定时使用的同一相机以相同方式固定在车上。A 取迷宫起步时的机器人参考点，
+x 从 A 到 B，+y 在车头左边，+z 向上。Tag 1、Tag 2 均固定。两张标签独立估计六自由度，
无需两张同时可见；不会沿用 2.1 的 Tag 1 地图或强加相同的标签高度。全程机器人在水平地面上。

终端 1：相机已经发布图像和内参时，只启动感知：
~~~bash
ros2 launch my_package lab5_part2.launch.py experiment:=part21 record_data:=false
~~~
这里 part21 仅用于开启感知、停用运动。相机也要由工作站启动时追加 start_camera:=true 与实测设备/内参路径。
若已有 camera → 1、camera → 2 检测节点，无需重复启动。采用识别两个 ID 的 lab5_apriltag_params.yaml。

终端 2：加载同一工作空间。CALDIR 指向已有 2.1 result.yaml 的文件夹；MAPDIR 必须是新目录：
~~~bash
MAPDIR="$HOME/lab5_runs/maze_map_$(date +%Y%m%d_%H%M%S)"
ros2 run my_package lab5_maze_survey --calibration "$CALDIR/result.yaml" --output "$MAPDIR"
~~~
程序依次收 Tag 1 和 Tag 2，每张 5 个实测摆位；前 3 个拟合，末 2 个独立验证。
预设摆位见程序提示（米、米、度）。Tag 1 在 B→C 段、Tag 2 在 C→D 段各选能看清整张标签的点。
把机器人中心对地面标记，角度相对 A 的 +x，逆时针为正。若需调整位置或朝向，输入实际尺量的 x y yaw。
按 Enter 表示车确实位于当前预设标记。看到 Saved 后再动车。
samples.csv 有原始带时间戳的 TF；errors.csv 有留出验证误差；
matrices.yaml 有固定的 R_T_C 和两个 O_T_M；maze_vision.yaml 是可加载的完整 ROS 参数文件。
只有采完两张标签才发布最终配置。相机外参复用，标签高度从本次观测求得。

对照各标签两次 holdout 的位置/航向误差以及尺量高度、轴向后，编辑本轮 maze_vision.yaml 中
camera_extrinsic_verified、tag_map_verified；核对通过才设 true。结束感知启动，把车放回 A 朝 +x。
~~~bash
ros2 launch my_package lab5_part2.launch.py experiment:=maze maze_vision_config:="$MAPDIR/maze_vision.yaml" allow_motion:=false
~~~
在已知摆位验证 /vision/tag1/pose、/vision/tag2/pose。正式走迷宫前，在原配置
lab5_route.yaml 和 lab5_mux.yaml 中核对 geometry_verified、tag_map_verified，按之前流程重新构建加载。
停掉禁动启动，把车放回 A 后重新启动（保留相同相机参数）：
~~~bash
ros2 launch my_package lab5_part2.launch.py experiment:=maze maze_vision_config:="$MAPDIR/maze_vision.yaml" allow_motion:=true trial_label:=maze_survey_run
~~~
