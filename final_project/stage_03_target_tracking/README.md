# 阶段三：相机参数与 AprilTag 目标定位

本阶段已经完成仿真相机参数、AprilTag 36h11 检测、目标相对于底盘的位姿、目标丢失与恢复判断。继续复用阶段二的机器人、底盘、云台和软件停止保护，尚不自动行走或自动追踪云台。

## 模块与数据流

```text
stage_03_target_tracking/
├── ros2_ws/src/
│   ├── lighting_camera/                相机模型、图像坐标系、同步 CameraInfo
│   ├── lighting_tag_perception/
│   │   └── lighting_tag_perception/
│   │       ├── detector.py             AprilTag 解码、角点、PnP 与质量筛选
│   │       ├── detector_node.py        同步图像输入、检测消息、标注图像
│   │       ├── tracker_node.py         ID 选择、坐标变换、丢失与超时
│   │       └── geometry.py             刚体变换运算
│   ├── lighting_tracking_interfaces/   标签观测与有效性明确的目标消息
│   └── lighting_tracking_bringup/      组合启动、参数、标签场景、RViz 配置
├── tools/generate_tag_assets.py        生成精确标签图案、模型和相机参数文件
├── scripts/                           构建、启动、操作和验收入口
├── tests/                             投影测试及真实 Gazebo 相机验收
└── artifacts/                         日志、相机截图与测试结果
```

```mermaid
flowchart LR
    SIM[阶段二模型 + 阶段三标签场景] -->|相机图像| CAM[lighting_camera]
    CAM -->|同时间戳图像与 CameraInfo| DET[AprilTag 检测 + PnP]
    DET -->|光学坐标系标签位姿| TRACK[目标 ID 选择 + 时刻对应的 TF]
    TF[机器人与云台关节 TF] --> TRACK
    TRACK --> STATUS[相对底盘位置、方向、有效状态]
    DET --> IMG[RViz 标注相机画面]
    TRACK --> MARKER[RViz 目标位置标记]
```

检测器不读取场景真值，也不使用标签的预设位置推算结果。只有验收程序读取仿真真值，用来独立计算误差。

## 启动和操作

在 **Ubuntu 22.04 终端**中运行。先关闭阶段二仿真窗口；阶段二与阶段三的普通启动使用相同控制话题，应一次运行一套。当前电脑已经构建完成。

```bash
cd /mnt/e/e/7730/final_project/stage_03_target_tracking
bash scripts/run_sim.sh
```

外层窗口继续使用已验证的 WSL 兼容显示方式。左侧是 Gazebo，右侧是 RViz。RViz 的 **AprilTag Camera** 显示绿色检测框、ID 和相机到标签的空间距离；三维视图中的绿色球表示估计的标签中心。默认目标是机器人前方的 ID 0。

另开 Ubuntu 终端控制底盘，或控制云台：

```bash
cd /mnt/e/e/7730/final_project/stage_03_target_tracking
bash scripts/run_keyboard.sh
```

```bash
cd /mnt/e/e/7730/final_project/stage_03_target_tracking
bash scripts/move_joints.sh --pan-deg 10 --tilt-deg 5 --lift 0.12
# 回到初始关节位置
bash scripts/move_joints.sh --pan-deg 0 --tilt-deg 0 --lift 0
```

查看相对底盘的数值结果：

```bash
cd /mnt/e/e/7730/final_project/stage_03_target_tracking
bash scripts/watch_target.sh
```

其中 `pose.position` 的单位为米，底盘坐标系 **x 向前、y 向左、z 向上**。标签初始世界位置为 (3, 0, 1) m；底盘原点约在地面上方 0.22 m，因此初始相对底盘高度约为 0.78 m。画面中的距离以相机为原点，`/target/status` 的距离以底盘为原点，两个数值不必相同。

把云台转离标签或驾驶机器人离开可见范围后，`valid` 变成 `false`，绿色目标标记消失；再次看到标签会恢复定位。关闭最外层窗口或在启动终端按 Ctrl+C，可结束本次仿真。

无界面运行：

```bash
bash scripts/run_sim.sh gui:=false rviz:=false
```

## 相机参数

参数入口是 `ros2_ws/src/lighting_tracking_bringup/config/stage3.yaml`。同一份参数同时传给 Gazebo 相机和 CameraInfo 节点，避免两者不一致。

| 参数 | 当前值 |
|---|---|
| 分辨率 | 640 × 480 |
| 水平视场角 | 1.05 rad，约 60.16° |
| 设定帧率 | 10 Hz（按仿真时间） |
| fx / fy | 552.467032 px |
| cx / cy | 320 / 240 px |
| 畸变模型与系数 | plumb_bob，五个系数为 0 |
| 图像坐标系 | camera_optical_frame：x 向右、y 向下、z 向前 |
| 相机安装与云台变换 | 复用阶段二 URDF 的 camera_link → camera_optical_frame 和各关节 TF |

这里使用理想针孔模型：`fx = width / (2 tan(horizontal_fov / 2))`，方形像素令 `fy = fx`。构建时会同时导出标准形式的 `config/camera_info_sim.yaml`。验收将这些内参与 Gazebo 自己发布的 CameraInfo 比较，最大矩阵元素差约 0.000047 px。

这些是**仿真相机的已知参数，不是对真实相机做过棋盘格标定的结果**。真实相机确定后，应使用实测内参、畸变和安装变换替换当前理想模型。当前图像无畸变，不需要重采样去畸变。

## 标签与位姿计算

- 使用 AprilTag **36h11**，默认追踪 **ID 0**。
- 黑色外边框的边长为 **0.32 m**；包括白色留边的板宽为 **0.40 m**。PnP 使用黑色方形边长。
- 精确图案在 `models/apriltag_0/tag36h11_0.png`；ID 1 是错误目标选择验收的干扰标签。
- 模型由精确黑白格生成，白色材质使用自发光保持基准对比度；当前验收未覆盖真实光照、模糊或遮挡噪声。
- 使用 OpenCV 的 AprilTag 专用四边形提取与 36h11 解码。四角像素和已知尺寸用于 IPPE square / iterative PnP，选择深度为正、重投影误差较小的解。
- 当前质量门限：最短边至少 16 px，角点重投影均方根误差不超过 1.5 px。
- 标签坐标系 x 沿印刷图案向右、y 向上、z 从图案表面向外。
- 定位点是**标签中心**；后续若需要人物中心或指定打光点，需要再增加标签到该点的偏移。

单平面标签接近正对相机时，朝向估计比中心位置更容易受像素量化影响；本次场景的平均朝向误差最高约 7.9°。阶段四的指向控制应优先使用目标中心位置。

## 输出接口与丢失规则

| 接口 | 类型 | 含义 |
|---|---|---|
| /vision/image | sensor_msgs/Image | 正确光学坐标系的图像 |
| /vision/camera_info | sensor_msgs/CameraInfo | 与图像完全相同时间戳的相机参数 |
| /tags/detections | lighting_tracking_interfaces/TagDetectionArray | 所有通过质量筛选的标签；空数组表示该帧没有可用标签 |
| /tags/debug_image | sensor_msgs/Image | 检测框、ID、距离和坐标轴 |
| /target/status | lighting_tracking_interfaces/TargetEstimate | 有效性、原因、ID、底盘坐标系位姿、距离和角度 |
| /target/visible | std_msgs/Bool | 目标是否有有效的最新定位 |
| /target/pose | geometry_msgs/PoseStamped | 仅在新定位有效时发布 |
| /target/markers | visualization_msgs/MarkerArray | RViz 定位标记 |
| base_link → target_tag | TF | 图像时刻的估计目标变换 |

`TargetEstimate` 的距离是三维距离；方位角为 `atan2(y,x)`，仰角为 `atan2(z,sqrt(x²+y²))`，角度单位为弧度。

位置按**图像采集时刻**的相机 TF 转换，不使用云台“现在”的姿态。若新一帧的 TF 尚未到达，则短暂等待，保留仍在 0.75 秒有效期内的上一条估计，不重发旧位姿或修改其采集时间；图像在等待中一旦过期也会被拒绝。这样正常的消息延迟不会造成标记闪烁。目标不在视野、出现重复目标 ID、时间戳无效、坐标变换长期不可用时均输出无效状态。没有新图像超过 0.75 秒时，使用墙钟触发超时，即使仿真时钟暂停也能清除有效状态。

后续控制模块应先检查 `/target/status.valid` 和消息新鲜度，再使用位姿。无效消息的数值字段已清空；`/target/pose` 停止发布，RViz 标记被删除。TF 缓存仍可能保留旧变换，不能仅凭“能查到 target_tag”判断目标仍可见。

常见状态原因：`tracking`、`target_not_found`、`image_timeout`、`waiting_for_transform`、`transform_timeout`。

## 构建、依赖与验收

修改代码、相机参数或标签尺寸后：

```bash
cd /mnt/e/e/7730/final_project/stage_03_target_tracking
bash scripts/build.sh
bash scripts/test.sh
# 同一套验收，同时打开 Gazebo 和 RViz
LIGHTING_ACCEPTANCE_GUI=1 bash scripts/test.sh
```

构建脚本更新阶段二共享包，然后构建阶段三。两个阶段分别保存在 Ubuntu 的 `~/.cache/lighting_robot/stage_02` 和 `stage_03`，源代码仍在各自阶段目录。阶段二新增了可传入的场景、显示和相机参数，原来的 320×240 等默认值保持不变。

本机使用 Ubuntu 系统 Python 3.10、OpenCV 4.5.4、NumPy 1.21.5，以及 ROS 的 cv_bridge、message_filters 和 TF2。阶段三脚本设置 `PYTHONNOUSERSITE=1`，避免用户目录中的另一套 OpenCV/Python 包覆盖系统依赖，没有修改全局 Python 安装。

迁移到已安装 Humble / Fortress 的新电脑，可在本阶段目录执行：

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths ../stage_02_robot_control/ros2_ws/src ros2_ws/src --ignore-src --rosdistro humble -y
sudo apt install xserver-xephyr openbox xauth x11-utils
bash scripts/build.sh
```

本机验收结果：

- **6 项单元测试通过**：内参、正视与斜视 PnP、空图像与无效参数、等待坐标变换时图像过期，以及短暂消息延迟时保留有效估计。
- **60 项 Gazebo 集成检查通过**，无界面和带界面运行都已验证，包含持续跟踪时不错误报告丢失。
- **阶段二 47 项回归检查通过**：底盘、关节及软件停止保护未受影响。
- 覆盖原始图像、Gazebo 原生内参比对、正确光学坐标系、时间戳、1.8/3/4 m 距离、左右偏移与倾斜、云台变化、实际底盘移动、错误 ID、离开视野、重新识别，以及仿真暂停后超时和恢复。
- 当前测试的最大位置误差约 **3.44 cm**；这仅代表当前理想标签和已测场景。
- 仿真设定为 10 Hz。按墙钟计时，单独无界面运行约 **9.7 Hz**，带界面约 **6.7–8 Hz**；同时运行演示和另一套验收时约 **5.3 Hz**。这些数值反映本机不同运行负载。

`artifacts/acceptance_headless_results.json` 与 `acceptance_gui_results.json` 保存两种运行的详细结果，`stage2_regression_results.json` 保存回归记录，`apriltag_camera.png` 保存实际相机标注图。

## 参考

- [OpenCV AprilTag/ArUco 接口](https://docs.opencv.org/4.5.3/d9/d6a/group__aruco.html)：36h11 字典与角点提取接口。
- [OpenCV PnP 与 IPPE square](https://docs.opencv.org/4.9.0/d5/d1f/calib3d_solvePnP.html)：四角点顺序和位姿解算约定。
- [AprilTag 官方说明](https://github.com/AprilRobotics/apriltag/blob/master/README.md)：标签尺寸与位姿估计。
- [Gazebo Fortress ROS 2 集成](https://gazebosim.org/docs/fortress/ros2_integration/)：仿真图像和 ROS 消息桥接。

