# 阶段四 B：单面 AprilTag 正面圆弧绕行

本模块复用阶段二底盘、阶段三相机与单标签定位、阶段四 A 灯头跟踪。保留现有 ID 0 单面标签，底盘在标签正面完成一段圆弧，pan/tilt 持续对准标签中心；也支持绕行中改变 lift。完成指定角度后底盘停止，灯头继续跟踪。

这是静止目标、无障碍场景中的局部绕行控制。没有完整 360° 绕行、移动目标预测或 Nav2 避障；这些能力不属于本次验收。

## 运行

先关闭其他阶段的仿真窗口，在 **Ubuntu 22.04 / ROS 2 Humble** 终端运行：

```bash
cd /mnt/e/e/7730/final_project/stage_04_orbit_and_aim
bash scripts/run_orbit_sim.sh
```

灯头自动瞄准，但底盘不会自行起步。在第二个 Ubuntu 终端发出请求：

```bash
cd /mnt/e/e/7730/final_project/stage_04_orbit_and_aim
# 半径 2 m，最高 0.15 m/s，俯视逆时针走 20° 后停下
bash scripts/orbit.sh start --radius 2 --speed 0.15 --angle 20 --direction ccw
# 上一段完成后，顺时针走 40°，越过原来的起点
bash scripts/orbit.sh start --radius 2 --speed 0.15 --angle 40 --direction cw
```

程序先调整到指定半径，再原地转到圆的切线方向，最后沿圆弧行驶。半径按标签中心到机器人底盘中心的**水平距离**计算。`ccw`/`cw` 是俯视的逆时针/顺时针。首次靠近和转向也属于正常动作，不能把原地调整朝向误认为没有开始执行。

默认命令等待动作结束并打印进度；此时 `Ctrl+C` 会取消该动作。加 `--no-wait` 可在接收请求后返回终端，有限圆弧仍继续执行。任意终端都可查看或停止：

```bash
bash scripts/orbit.sh status
bash scripts/orbit.sh stop
```

允许半径 1.5–3.5 m、速度 0.04–0.20 m/s、圆弧角度 5–60°。请求起点和终点都必须位于**视觉估计的标签正面 ±45°** 内；超出时拒绝请求并显示估计的起止角度，应改方向或减小角度。不是在所有位置都能再次沿同一方向执行 20°。运行中的保护边界为 ±50°，用于给估计噪声留出余量；它不保证遮挡情况下仍能检测标签。

## 键盘接管、升降与恢复

原来的键盘和升降脚本可同时使用：

```bash
bash scripts/run_keyboard.sh
# 从另一个终端调整高度，保留自动瞄准
bash scripts/move_lift.sh --lift 0.25 --duration 3
```

- 启动键盘但不按键，不会取消绕行。
- `W/S/A/D` 取消自动绕行并接管底盘；空格取消绕行并停止底盘。灯头继续自动跟踪。
- `X` 急停底盘与云台；`C` 解除急停。然后先 `bash scripts/set_aim.sh on`，再重新发出绕行请求。
- 明确检测不到目标、灯头偏差过大、关节限位或退出自动瞄准会停止并结束当前绕行。短暂的数据/TF 延迟先令底盘保持停止，最多等待 0.6 s 恢复；超时则结束请求。已结束的请求不会因为重新看到标签或复位而自动恢复。
- 普通关节指令若包含 pan/tilt，会切到手动灯头模式并停止绕行；仅指定 lift 可保留跟踪。

原来的 `bash scripts/run_sim.sh` 仍然启动阶段四 A 的单标签键盘跟踪。只有 `run_orbit_sim.sh` 启用底盘选择器和绕行服务。同一 ROS 域不要同时启动两个仿真入口。

## 按模块组织

| 模块 | 文件位置（相对本阶段） | 职责 |
|---|---|---|
| 绕行接口 | `ros2_ws/src/lighting_orbit_interfaces/` | `RunOrbit.srv` 请求与 `OrbitStatus.msg` 状态 |
| 圆弧控制数学 | `ros2_ws/src/lighting_orbit_control/lighting_orbit_control/polar.py` | 半径接近、切线对齐、圆弧速度、末端减速、正面边界 |
| 底盘输入选择 | `ros2_ws/src/lighting_orbit_control/lighting_orbit_control/base_mux.py` | 键盘接管、手动命令时效、限速 |
| ROS 控制节点 | `ros2_ws/src/lighting_orbit_control/lighting_orbit_control/orbit_node.py` | 视觉/TF 输入、阶段切换、保护、进度及 RViz 图形 |
| 操作入口 | `ros2_ws/src/lighting_orbit_control/lighting_orbit_control/cli.py` | 开始、停止、状态、等待与取消 |
| 组合启动 | `ros2_ws/src/lighting_orbit_bringup/` | 独立 launch、配置、RViz 布局；复用原来的单标签场景 |
| 验收 | `tests/orbit/`、`artifacts/orbit/` | 单元测试、Gazebo 集成测试、独立误差记录 |

所有新增包与阶段四 A 的包并列，仍构建到 WSL 的 `~/.cache/lighting_robot/stage_04/`。未复制机器人、相机或灯头控制包。共同基础只增加了可配置的底盘输入话题，以及键盘明确的接管事件；旧启动入口使用原默认值。

```mermaid
flowchart LR
  C[相机图像与内参] --> D[AprilTag 检测与相对位姿]
  D --> A[原有灯头跟踪] --> M[云台管理器] --> J[lift / pan / tilt]
  D --> O[标签坐标中的正面角度]
  A --> R[接近半径 / 调整朝向 / 圆弧控制]
  O --> R
  R --> S[底盘输入选择]
  K[键盘与接管事件] --> S
  S --> G[原有急停与超时保护] --> B[差速底盘]
  G --> M
```

## 控制方法与坐标

令 `r` 为相机估计目标的水平距离，`β` 为目标相对底盘前方的方位角，`R` 为要求半径，`s=+1/-1` 表示逆/顺时针。圆弧阶段使用：

```text
β_des = s × (π/2 − atan2(0.45 × (r−R), v_nominal))
eβ    = wrap(β − β_des)
v     = v_nominal × max(0, cos(eβ))²
ω     = v × sin(β) / r + 1.2 × eβ
```

转速限制为 ±0.25 rad/s；靠近半径阶段前后速度限制为 ±0.12 m/s。圆弧末端按剩余角度减速，剩余角度不超过 0.5° 时发出零速度。实际停止误差另用仿真真实轨迹测量。

灯头继续使用原有的“图像时刻转换到 odom → 当前时刻转回底盘”补偿。圆弧进度与正面边界在**每帧重新观测的标签坐标**中计算；odom 仅补偿图像到控制之间的短时延迟，不把第一次观测永久固定在 odom 中。这样不会把原地转向造成的轮式里程计漂移当成目标移动。正面角度采用 0.2 s 时间常数滤波。

`/orbit/status` 报告 `approaching`、`aligning`、`orbiting`、`waiting_input`、`completed` 或停止原因。RViz 蓝色线为本次请求圆弧，橙色线为底盘里程计轨迹；灯头射线沿用绿色/橙色指向误差显示。RViz 的 odom 轨迹不是仿真真实轨迹，实验误差使用下面的独立记录。

## 测试与记录

```bash
bash scripts/build.sh
bash scripts/test_orbit.sh
LIGHTING_ACCEPTANCE_GUI=1 bash scripts/test_orbit.sh
# 命令行完成、参数拒绝、Ctrl+C 取消、显式停止
bash scripts/test_orbit_cli.sh
# 原阶段四 A 的回归
bash scripts/test.sh
```

验收在独立 ROS 域与 Gazebo 分区运行，退出时仅清理测试启动的程序。`artifacts/orbit/headless/` 与 `artifacts/orbit/gui/` 分别保存检查结果、逐帧位置/半径/灯头误差与状态事件。验收计算灯头误差时使用 Gazebo 底盘真实位姿、实际关节 TF 和场景标签位置；控制节点不订阅 `/sim/ground_truth`。

2026-11-06 验证：**14 项单元测试，93 项后台仿真检查和 93 项带窗口检查通过**。两轮均包含逆时针 20°、顺时针 40°、绕行同时升降、实际键盘接管、短暂视觉延迟恢复、长时间断流、目标移出视野、控制节点暂停、仿真暂停、关闭自动瞄准、急停及复位不恢复旧动作。

实际命令行另通过 **14 项检查**，验证 2.2 m 半径请求完成、状态查询、非法参数拒绝、`Ctrl+C` 先取消再退出、`--no-wait` 与显式停止。结果见 `artifacts/orbit/cli_results.json`。原阶段四 A 的 **29 项单元测试和 112 项后台回归检查**也通过，结果见 `artifacts/orbit/stage4a_regression.json`。回归测试会等实际键盘消息到达后再开始计时，运动距离等验收阈值保持原值。

下表仅统计圆弧行驶阶段（包含该段的升降），不把靠近目标和原地转向算入圆弧精度：

| 场景 | 实际扫过角度 | 半径 RMS / 最大误差 | 灯头 RMS / 最大误差 |
|---|---:|---:|---:|
| 后台，逆时针 20° | 19.34° | 2.22 / 4.97 cm | 0.89 / 1.97° |
| 后台，顺时针 40° | 39.11° | 0.92 / 1.15 cm | 0.31 / 1.15° |
| 带窗口，逆时针 20° | 19.52° | 2.19 / 5.02 cm | 0.92 / 2.03° |
| 带窗口，顺时针 40° | 39.16° | 1.00 / 1.17 cm | 0.44 / 1.88° |

正常圆弧行驶样本的目标有效率均为 100%；故障注入期间会保持停止或结束请求，并单独记录为 `waiting_input` / `stopped`。这里的误差为理想仿真相机与当前模型的测试结果，不代表真实硬件精度。

![实际轨迹和灯头误差](artifacts/orbit/orbit_validation.png)

完整统计见 `artifacts/orbit/summary.csv`。可用 `tools/plot_orbit_results.py` 从已通过的两轮记录重新生成图像。绕行节点对小型刚体变换采用解析旋转/平移，并将自己的 OpenBLAS 线程数设为 1，避免通用矩阵求逆引起不必要的 CPU 开销；不改动全局系统设置。
