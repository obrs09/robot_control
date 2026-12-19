# 阶段二：机器人模型与手动控制

本阶段建立可复用的仿真机器人，完成底盘键盘操作和三个机构关节的独立控制。尺寸、质量、速度和行程都是初步仿真假设，实验室底盘和硬件选型明确后再调整。

## 模块分工

```text
stage_02_robot_control/
├── ros2_ws/src/
│   ├── lighting_description/   URDF/Xacro 模型和关节行程
│   ├── lighting_sim/           Gazebo 场景、相机和 ROS 桥接
│   ├── lighting_control/       键盘输入、速度保护、关节命令、控制器配置
│   └── lighting_bringup/       组合启动和 RViz 显示配置
├── scripts/                   编译、启动、操作、测试入口
├── tests/acceptance.py         自动仿真验收
└── artifacts/                 本机生成的日志与验收结果
```

模型由两轮差速底盘、低摩擦支撑轮、升降杆、水平旋转关节、俯仰关节、灯头外形和随动相机组成。`robot.yaml` 集中保存轮距、轮半径和关节行程；外形与质量在各 Xacro 文件内。

```mermaid
flowchart LR
    K[键盘 keyboard] -->|/teleop/cmd_vel| G[command_guard\n限速、超时、急停]
    G --> B[diff_drive_controller]
    J[关节命令 joints\n行程校验、轨迹时长] --> M[joint_trajectory_controller]
    G -->|急停时保持当前关节位置| M
    B --> P[Gazebo 物理模型]
    M --> P
    P --> S[joint_states / odom]
    S --> R[robot_state_publisher → RViz]
    P --> C[相机 → ros_gz_bridge → ROS Image]
```

## 启动

以下命令在 **Ubuntu 终端**运行。当前电脑的依赖已经安装。

从 PowerShell 用 `wsl -d Ubuntu --cd ~` 进入已配置的 Ubuntu 22.04.5。若 Ubuntu 提示符带 `(base)`，做 ROS Python 开发前先执行 `conda deactivate`；本机 Conda 的 Python 是 3.12，Humble 使用系统 Python 3.10。测试脚本已明确选择系统 Python。

首次使用或修改代码后编译：

```bash
cd /mnt/e/e/7730/final_project/stage_02_robot_control
bash scripts/build.sh
```

终端一：启动 Gazebo 和 RViz，等待 `base_controller` 与 `mast_controller` 显示已激活。

```bash
cd /mnt/e/e/7730/final_project/stage_02_robot_control
bash scripts/run_sim.sh
```

终端二：启动底盘键盘控制，保持键盘焦点在这个终端。

```bash
cd /mnt/e/e/7730/final_project/stage_02_robot_control
bash scripts/run_keyboard.sh
```

| 按键 | 操作 |
|---|---|
| W / S | 前进 / 后退，0.18 m/s |
| A / D | 左转 / 右转，0.5 rad/s |
| 空格 | 停止底盘 |
| X | 软件急停：停止底盘并保持升降、云台位置 |
| C | 解除软件急停，之后需要新的运动命令 |
| Esc / Ctrl+C | 退出键盘节点 |

按住或连续按方向键移动。程序通过按键重复判断持续输入，松开后约 0.25 秒发送零速度；系统初始按键重复延迟可能造成起步停顿。控制节点超过 0.35 秒收不到有效输入会发送零速度，底盘控制器另有 0.4 秒超时保护。零速度命令仍经过加速度限制减速。

终端三：分别控制三个关节；没有指定的关节保持当前反馈位置。

```bash
cd /mnt/e/e/7730/final_project/stage_02_robot_control
bash scripts/move_joints.sh --lift 0.15
bash scripts/move_joints.sh --pan-deg 30
bash scripts/move_joints.sh --tilt-deg 15
# 同时回到初始位置
bash scripts/move_joints.sh --lift 0 --pan-deg 0 --tilt-deg 0
```

`--lift` 使用米，两个旋转参数使用度。可加 `--duration 3` 指定期望时长；程序会根据位移和配置速度自动延长过短的时长。当前行程：升降 0–0.35 m，水平旋转约 ±149°，俯仰约 ±45.8°；正俯仰朝上。

图形窗口可用以下选项关闭：

```bash
bash scripts/run_sim.sh gui:=false rviz:=false
```

结束时在启动仿真的终端按 Ctrl+C。不要同时启动两份普通仿真；自动验收使用独立通信域。

### 本机 WSL 图形兼容模式

本机的 WSLg 显示客户端在 Gazebo 和 RViz 两个独立 3D 窗口同时运行时会出现无响应，而后台仿真继续运行。`run_sim.sh` 现在在 WSLg 环境下自动使用兼容模式，启动命令不变：

```bash
bash scripts/run_sim.sh
```

会打开一个名为 **Lighting Robot - Gazebo and RViz** 的外层窗口，里面左侧是 Gazebo、右侧是 RViz。直接用鼠标操作里面的菜单和视角。RViz 已补齐 Interact、Move Camera、Select 等工具。底盘键盘控制仍在另一个 Ubuntu 终端运行。

兼容模式使用 Xephyr + Openbox 管理内部窗口，两侧查看器使用软件渲染。Gazebo 查看器改用 Ogre 2，处理原来 Ogre 1 查看器出现的灰屏闪烁；Gazebo 物理和相机服务单独运行，相机保留原来的 NVIDIA + Ogre 1 渲染路径。默认将窗口并排摆放，方便同时查看。关闭最外层窗口或在启动终端按 Ctrl+C，会一并清理本次启动的仿真和窗口进程。

2026-11-05 兼容模式的菜单、视角操作、关闭后重新启动和 47 项功能验收已通过；之后用户反馈 Ogre 1 的 Gazebo 画面仍闪烁，因此切换查看器至 Ogre 2。新配置已验证菜单、鼠标缩放及两侧画面随关节运动更新，测试关节已回零。15 秒采样中仿真速度为真实时间的 0.951 倍，相机 9.53 Hz，关节状态 95.13 Hz。用户随后确认“不再闪烁，鼠标操作正常”，本机图形兼容问题已完成验证。此前 47 项验收使用的是 Ogre 1 查看器。这属于绕开显示客户端问题的方案，未修复 WSLg 本身。

新电脑需要额外安装以下小型显示组件；本机已经安装：

```bash
sudo apt install xserver-xephyr openbox xauth x11-utils
```

公共显示启动器在 `../environment_setup/run_gui_desktop.py`；每次窗口会话的日志保存在 `artifacts/gui_sessions/`。不写入 Windows 的 `.wslconfig` 或 `.wslgconfig`。无界面运行继续使用前面的 `gui:=false rviz:=false`；其他环境如需原生独立窗口，可使用 `LIGHTING_GUI_MODE=native bash scripts/run_sim.sh`。

## 接口和后续复用

| 接口 | 类型 | 用途 |
|---|---|---|
| `/teleop/cmd_vel` | `geometry_msgs/Twist` | 手动底盘输入 |
| `/base_controller/cmd_vel_unstamped` | `geometry_msgs/Twist` | 保护节点输出，属于底层接口 |
| `/base_controller/odom` | `nav_msgs/Odometry` | 轮编码器里程计 |
| `/joint_states` | `sensor_msgs/JointState` | 两个轮子和三个机构关节的状态 |
| `/mast_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` action | 三关节轨迹执行 |
| `/emergency_stop` | `std_msgs/Bool` | `true` 锁定停止，`false` 不会解除 |
| `/reset_emergency_stop` | `std_srvs/Trigger` | 显式解除停止 |
| `/control/emergency_stopped` | `std_msgs/Bool`，持久状态 | 当前软件急停状态 |
| `/camera/image_raw` | `sensor_msgs/Image` | 灯头相机，320×240 RGB，10 Hz |
| `/sim/ground_truth` | `tf2_msgs/TFMessage` | 仿真真值，仅供验收与误差比较 |
| `/clock` | `rosgraph_msgs/Clock` | 仿真时间 |

后续自动模式需要先增加手动/自动命令选择模块，再经过保护节点驱动底盘。后续关节控制也需要遵守急停状态；直接发布底层控制器接口能够绕过当前上层保护。此处是仿真软件停止机制，实物阶段需接入硬件停止接口。

当前没有目标检测、绕行、Nav2、真实灯光照度模拟或真实电机 PID 调参；灯头目前是可运动的几何模型。相机已出图，标定信息与 AprilTag 在阶段三完善。

## 验收与环境

2026-11-05 本机验收：47 项自动检查全部通过。底盘前进实测约 0.358 m；受限速度实测 0.250 m/s；控制器就绪后的升降峰值速度约 0.113 m/s。运动中急停同时停止底盘和云台，受中断的关节命令正确返回失败。Gazebo 与 RViz 已检查模型显示，RViz 的全局状态为 OK。

使用的控制包版本：`gz_ros2_control 0.7.21`、`diff_drive_controller / joint_trajectory_controller / joint_state_broadcaster 2.54.1`、`ros_gz 0.244.26`。数值仅代表当前简化模型的仿真结果。

```bash
cd /mnt/e/e/7730/final_project/stage_02_robot_control
bash scripts/test.sh
# 同样的 47 项检查，同时打开并验证兼容模式启动路径
LIGHTING_ACCEPTANCE_GUI=1 bash scripts/test.sh
```

检查真实 Gazebo 位移、前进/后退/转向、键盘输入、输入超时、限速、异常数值拒绝、三个关节实际位置、越界拒绝、急停保持、解除后不恢复旧命令和回零。输出在 `artifacts/acceptance_results.json`、`acceptance.log`、`simulation.log`；失败项会令脚本返回非零。

源代码保留在 Windows 项目目录，编译输出放在 Ubuntu 的 `~/.cache/lighting_robot/stage_02/`，避免 Windows 文件系统影响 ROS 构建。可用 `STAGE2_BUILD_ROOT` 修改这个路径。修改源代码或配置后需重新运行 `build.sh`。

阶段一已提供 ROS Humble、Fortress、colcon、rosdep。阶段二增加的包是 `ros-humble-gz-ros2-control`、`ros-humble-diff-drive-controller`、`ros-humble-joint-trajectory-controller`、`ros-humble-joint-state-broadcaster`。迁移到另一台已完成阶段一的电脑时，可以运行：

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths ros2_ws/src --ignore-src --rosdistro humble -y
```

本机相机服务继续使用 NVIDIA + Ogre 1，兼容模式的 Gazebo 查看器使用软件 Ogre 2，Qt 使用 xcb；显示设置均限定在项目启动进程内。升降关节的物理止挡比可命令行程各多 1 cm，并使用单独的较高物理速度上限，以避开 DART 的直线关节速度限位问题。命令校验仍限制在 0–0.35 m，轨迹按 0.15 m/s 规划；验收同时检查实际升降速度和回零后再次升起。

参考：[ROS 2 控制集成](https://control.ros.org/humble/doc/gz_ros2_control/doc/index.html)、[差速控制器](https://control.ros.org/humble/doc/ros2_controllers/diff_drive_controller/doc/userdoc.html)、[关节轨迹控制器](https://control.ros.org/humble/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)、[Gazebo 直线关节问题记录](https://github.com/gazebosim/gz-sim/issues/2785)。
