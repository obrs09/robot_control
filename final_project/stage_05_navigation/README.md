# 阶段 5A：模拟激光雷达与障碍减速停车

在单面 AprilTag 正面圆弧绕行的基础上，添加激光雷达和底盘障碍保护。靠近运动路径上的障碍时减速，到停车阈值后锁定停止并结束当前绕行；**灯头继续跟踪标签，也可以继续调整 lift**。本阶段不规划绕开障碍的路线，Nav2 留给阶段 5B。

## 启动与演示

关闭其他阶段仿真窗口，在 Ubuntu 22.04 / ROS 2 Humble 终端运行：

```bash
cd /mnt/e/e/7730/final_project/stage_05_navigation
bash scripts/run_sim.sh
```

场景中保留原来的 ID 0 标签，并在默认逆时针圆弧上放置橙色方块。蓝色墙用于检查扫描距离。Gazebo 和 RViz 继续使用已验证的兼容显示窗口。RViz 显示红色雷达点、保护范围和 `CLEAR / SLOWING / STOPPED` 状态。

在另一个 Ubuntu 终端运行：

```bash
cd /mnt/e/e/7730/final_project/stage_05_navigation
bash scripts/orbit.sh start --radius 2 --speed 0.15 --angle 20 --direction ccw
```

底盘先调整半径和朝向，再开始绕行。在默认障碍位置，应看到减速和停车，当前绕行报告被障碍保护中断。这是预期结果，不是请求完成了全部 20°。

查看状态、移开障碍、复位，再发起一段新的圆弧：

```bash
bash scripts/navigation.sh status
bash scripts/obstacle.sh clear
bash scripts/navigation.sh reset
bash scripts/orbit.sh start --radius 2 --speed 0.15 --angle 10 --direction ccw
```

移开障碍不会自动恢复旧绕行。障碍仍在原保护路径上、雷达/反馈没有恢复，或还按着运动键时，复位会被拒绝。`obstacle.sh place` 将演示方块放回默认世界位置；该工具只移动测试道具，不参与机器人控制。

继续使用熟悉的操作：

```bash
bash scripts/run_keyboard.sh
bash scripts/move_lift.sh --lift 0.25 --duration 3
bash scripts/orbit.sh stop
```

键盘 `W/S/A/D` 接管底盘，空格停止，`X` 急停底盘和云台，`C` 解除急停。急停复位后，使用 `bash scripts/set_aim.sh on` 恢复灯头自动跟踪，再明确发起新的绕行请求。键盘速度也经过障碍保护，不能通过键盘绕过已锁定的停车。

直接运行阶段二的旧入口不会启用本阶段保护；阶段 5A 请使用本目录脚本。不要同时运行多个阶段的仿真。

## 按阶段、模块组织

| ROS 包 | 职责 |
|---|---|
| `lighting_lidar` | 独立雷达 Xacro、Gazebo/ROS 桥接、扫描坐标帧规范化 |
| `lighting_navigation_interfaces` | `ObstacleStatus.msg`：数据有效性、停车锁定、距离、速度比例及原因 |
| `lighting_obstacle_guard` | 扫描检查、运动路径距离、减速、停止锁定、复位、状态命令 |
| `lighting_navigation_bringup` | 组合前面阶段，提供独立场景、配置和 RViz 布局 |

代码位于 `ros2_ws/src/`，构建到 WSL 的 `~/.cache/lighting_robot/stage_05/`。前面阶段只增加可选的传感器扩展、启动配置和导航许可信号；原来的启动入口默认不开启这些选项。没有复制同名机器人、目标识别或云台控制包。

```mermaid
flowchart LR
  L[Gazebo GPU LiDAR] --> B[独立雷达桥接] --> S[scan_adapter /scan]
  S --> P[obstacle_guard 障碍保护]
  T[TF 与速度反馈] --> P
  O[阶段四绕行或键盘选择] -->|selected_cmd_vel| P
  P -->|safe_cmd_vel| G[原有 command_guard 急停与看门狗]
  G --> D[差速底盘]
  P -->|motion_permitted| O
  C[相机与 AprilTag 定位] --> A[原有灯头跟踪与云台管理] --> J[lift / pan / tilt]
```

底盘最终指令仍只有原来的 `command_guard` 一个发布者。新增保护节点是它唯一的上游来源；不会让两个节点竞争发布最终速度。保护节点失去响应时，下游看门狗停车，绕行节点也会因许可信号超时结束请求。

## 雷达与距离的含义

- 720 个水平采样点，360°，15 Hz，量程 0.10–8 m。
- `lidar_link` 相对 `base_link` 高 0.16 m，仿真离地约 0.38 m；与云台旋转、lift 伸长无关。
- 当前为理想化的无遮挡扫描平面：Gazebo 的可见性掩码排除自身底盘、立柱、升降杆及雷达外壳，保留外部物体。它不是实物安装方案；实际雷达位置需要解决立柱遮挡。扫描适配器不会删除或伪造近距障碍回波。
- `scan_adapter` 仅把已知的 Gazebo 传感器帧名映射到 `lidar_link`，保留采样时间及量程数据。URDF 固定关节合并后的传感器名称也被明确处理。
- `+inf` 表示量程内没有回波；NaN、负无穷、越界测距、缺少后方覆盖和不一致的角度元数据都会阻止运动。
- 雷达测量的是这一高度的平面，不能判断低矮物体、悬空障碍或地面坑洞。传感器近距裁剪与安装方式是理想化仿真配置，实物安装后需重新标定和验证。

保护使用半径 **0.34 m** 的圆形底盘包络，覆盖当前底盘矩形外形和轮子。在当前曲率下向前或向后预测最多 1.2 m 的运动路径，计算该包络首次接触扫描点前还能走多远。原地旋转检查周围距离，同时参考实际速度，避免新命令改变方向时漏掉尚未刹停的旧运动方向。

配置见 `ros2_ws/src/lighting_navigation_bringup/config/protection.yaml`：基础停车余量 0.15 m，另加速度对应的反应距离和制动距离；减速带 0.55 m。线速度和角速度使用相同缩放比例，以保持圆弧曲率。停车距离是相对于机器人包络边缘的余量，不是雷达到障碍的原始量程。

扫描和速度反馈同时检查仿真时间与真实时间。短暂的扫描/TF 到达顺序差异允许继续使用上一帧仍新鲜的数据，不修改它的时间戳；超过有效期则停止并要求复位。障碍保护不订阅仿真真实位置，也不读取道具的世界坐标。

传感器格式参考 [Gazebo Fortress 官方传感器文档](https://gazebosim.org/docs/fortress/sensors/) 和本机自带的 `gpu_lidar_sensor.sdf` 示例；实际渲染和帧名称以本机 Fortress 的运行测试为准。

本机 NVIDIA / WSL 的 Ogre 1 GPU LiDAR 在独立墙面实验中所有方向均错误输出 0.1 m。阶段 5A 因此为传感器服务启用 Ogre 1 软件渲染（4 个光栅化工作线程），软件路径实测墙面约 4.95 m；查看器继续采用已验证的兼容方式。前面阶段默认配置不变。复现诊断见 `tools/check_render.py`。

## 构建与测试

```bash
bash scripts/build.sh
bash scripts/test.sh
LIGHTING_ACCEPTANCE_GUI=1 bash scripts/test.sh
```

验收在独立 ROS 域和 Gazebo 分区中运行。后台与带窗口记录分别保存到 `artifacts/headless/`、`artifacts/gui/`。测试使用 Gazebo 真实底盘位姿和实际关节 TF，独立计算机器人到方块的余量和灯头指向误差；真实坐标仅用于测试。

2026-11-06 验收结果：**17 项单元测试、82 项后台检查、82 项带窗口检查全部通过**。Gazebo 与 RViz 的鼠标缩放已实际操作确认。测试包含前进/倒车减速停车、近距侧方障碍、停车后升降并瞄准、移开障碍不自行恢复、显式复位与新请求、雷达断流、保护节点暂停、急停与恢复。

兼容性回归：阶段 4B 原入口的 **14 项单元测试和 93 项后台检查全部通过**。回归测试在故意暂停绕行节点后，增加了 0.6 s 的新数据接收等待，避免把未暂停的灯头节点“已就绪”误当作绕行节点也已恢复；控制器本身的停车与拒绝条件没有放宽。

用户脚本另有 **12 项命令行检查通过**，记录在 `artifacts/cli/results.json`。测试客户端在等待子命令时持续接收可靠消息，避免未消费的测试订阅反向阻塞发布者。可复现为 `source scripts/common.sh` 后运行 `/usr/bin/python3 tests/cli_acceptance.py`；添加 `--keep-demo` 会检查默认 ROS 域没有冲突，再留下一个静止的带窗口演示。

| 实测指标 | 后台仿真 | 带窗口仿真 |
|---|---:|---:|
| 扫描频率 | 15.49 Hz | 15.22 Hz |
| 已知墙面距离（期望 4.95 m） | 4.95022 m | 4.95022 m |
| 遇障圆弧的最小车体包络余量 | 0.2613 m | 0.2620 m |
| 接近、转向、遇障绕行期间最大灯头误差 | 2.79° | 2.87° |
| 停稳后的灯头误差 | 0.010° | 0.010° |
| 移开障碍后完成新圆弧，最大灯头误差 | 1.18° | 1.20° |

这些是当前静态方块场景的实测结果，不代表任意障碍与实物系统的性能保证。所有停车保持检查中，独立位置测量未发现底盘漂移（阈值 1 cm）。原地转向阶段线速度为零，但角速度仍受保护，灯头持续补偿。

![减速、停车与灯头误差曲线](artifacts/gui/obstacle_stop.png)

详细检查结果见 `artifacts/headless/results.json`、`artifacts/gui/results.json`；时间序列为相邻目录的 `samples.json`、`events.json`，汇总为 `artifacts/summary.json`。执行 `source scripts/common.sh` 后，用 `/usr/bin/python3 tools/summarize.py` 可从记录重新生成图表。
