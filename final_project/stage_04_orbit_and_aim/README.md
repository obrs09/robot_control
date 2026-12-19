# 阶段四：灯头自动对准 AprilTag

环境沿用 Ubuntu 22.04、ROS 2 Humble、Gazebo Fortress。支持原地自动瞄准、**键盘驾驶时跟踪**，以及 **lift 升降过程中由 pan/tilt 自动补偿指向**；升降与底盘运动可以同时进行。

新增的 **阶段四 B：单面 AprilTag 正面圆弧绕行** 使用独立的模块、启动入口与测试，见 [绕行使用说明](ORBIT.md)。下面保留阶段四 A 的键盘跟踪操作。

## 启动与操作

先关闭阶段二、三的仿真窗口，避免同一 ROS 域中出现重复机器人。在 **Ubuntu** 的终端执行：

```bash
cd /mnt/e/e/7730/final_project/stage_04_orbit_and_aim
bash scripts/run_sim.sh
```

默认开启自动瞄准。机器人出现后，灯头会转向前方偏左、略高的 ID 0 标签。Gazebo 和 RViz 继续使用已验证的兼容显示窗口。RViz 的绿色箭头表示灯头正面射线；橙色表示偏差超过 2° 或触及关节范围，文字显示模式与视觉估计误差。

在第二个 Ubuntu 终端执行：

```bash
cd /mnt/e/e/7730/final_project/stage_04_orbit_and_aim
bash scripts/run_keyboard.sh
```

焦点放在这个终端，按住或重复按 `W/S` 前后走、`A/D` 左右转，空格停止底盘，`X` 急停底盘和云台，`C` 解除急停，`Esc` 退出键盘程序。解除急停后，自动瞄准保持关闭，需要重新开启：

```bash
bash scripts/set_aim.sh on
```

保持瞄准并调整升降杆：

```bash
bash scripts/move_joints.sh --lift 0.25 --duration 3
bash scripts/move_lift.sh --lift 0.05 --duration 3
```

第一条命令在当前自动模式下保留自动瞄准；第二个专用脚本要求已经开启自动模式，否则拒绝移动。`lift` 是升降杆伸长量（0–0.35 m），不是灯头离地高度。升降过程中，pan/tilt 根据实际关节反馈实时更新；完成后保持新高度并继续瞄准。可以在键盘驾驶的同时，从另一个终端发出升降指令。短时间的大行程请求会自动延长，以遵守升降限速。

自动/手动切换与直接指定关节角度：

```bash
bash scripts/set_aim.sh off
bash scripts/move_joints.sh --lift 0.12 --pan-deg 10 --tilt-deg 5
bash scripts/set_aim.sh on
```

`move_joints.sh` 只指定 lift 时保留当前模式；包含 `--pan-deg` 或 `--tilt-deg` 时会关闭自动瞄准，执行手动动作。也可用 `--manual --lift 0.12` 明确切到手动升降。等待反馈确认完成后脚本才报告成功。需要持续瞄准时，由用户指定 lift 高度，pan/tilt 留给自动控制。阶段四请使用本目录的脚本；旧阶段二、三关节命令会绕过本阶段管理器。

可选启动方式：

```bash
# 保持手动，方便观察开启自动前后的变化
bash scripts/run_sim.sh auto_start:=false
# 只运行仿真后台
bash scripts/run_sim.sh gui:=false rviz:=false
```

## 模块结构

| ROS 包 | 职责 | 主要文件 |
|---|---|---|
| `lighting_aim_interfaces` | 自动指向提议、状态、手动与升降请求接口 | `msg/`、`srv/MoveMast.srv`、`srv/MoveLift.srv` |
| `lighting_aim_control` | 带时间补偿的目标位置、解析指向角、误差和箭头 | `kinematics.py`、`aim_node.py` |
| `lighting_mast_manager` | 手动/自动选择、唯一云台输出、限速和超时保持 | `manager_node.py`、`limits.py`、`manual_cli.py` |
| `lighting_aim_bringup` | 组合前面阶段、场景与运行配置 | `launch/stage4.launch.py`、`config/stage4.yaml` |

四个包均位于 `ros2_ws/src/`，构建到 WSL 的 `~/.cache/lighting_robot/stage_04/`。直接复用阶段二模型与控制、阶段三相机与视觉，未复制同名 ROS 包。

共同基础新增 `light_frame`：灯板正面中心，位于 `lamp_link` 的 +X 方向 0.156 m，不改变机械结构。前面阶段的启动文件允许传入场景、RViz 配置和急停关节输出话题，默认行为保持原样。阶段四将旧急停关节输出重映射到 `/mast/safety_hold`，由新管理器根据急停状态统一控制云台。

阶段二键盘输入还修复了文本缓冲导致连续按键可能遗漏的问题：直接读取终端文件描述符，确保快速按“空格、C”仍能复位。

## 指向计算与移动补偿

```mermaid
flowchart LR
  A[阶段三 AprilTag 定位<br/>图像时刻的底盘坐标] --> B[历史 TF 转到 odom<br/>位置滤波]
  B --> C[当前 TF 转回底盘坐标<br/>补偿采集后的底盘运动]
  C --> D[解析计算 pan / tilt]
  D --> E[云台管理器<br/>模式选择与有效性检查]
  E --> F[连续衔接的短轨迹<br/>mast_controller]
  K[键盘] --> G[阶段二底盘保护] --> H[底盘]
  G -->|急停状态| E
  M[手动关节请求] --> E
  L[升降目标高度<br/>保留自动瞄准] --> E
  F --> V[关节反馈与 TF]
  V --> C
```

相机装在灯头下方，因此将标签放在图像中心并不等于灯光轴对准标签。本阶段明确让灯板 +X 轴对准目标中心。

设当前底盘坐标中的目标为 `p`，pan/tilt 转动中心为 `o`，令 `d = p - o`：

- `pan = atan2(d_y, d_x)`
- `tilt = atan2(d_z, sqrt(d_x² + d_y²))`

模型 tilt 轴为 -Y，正角度使灯头抬起。转动中心从 TF 获取，因此能适应不同升降高度。

升降期间，管理器用平滑曲线生成 lift 的短轨迹，并把最新自动 pan/tilt 目标合并到同一条三关节轨迹中。指向节点使用当前实际升降位置计算转动中心，持续重新求解所需角度。仍只有一个节点向底层云台控制器发送轨迹，避免升降指令与角度跟踪互相覆盖。

图像有处理延迟。先使用**图像时间戳**对应的 `odom ← base_link` 变换将目标保存到 odom，再用当前 `base_link ← odom` 变换计算现在的相对位置。位置滤波也在 odom 中进行，避免把底盘转弯当成目标运动。控制算法不读取 Gazebo 真值。

管理器连续衔接前一条轨迹的参考位置，避免每次从滞后的测量位置重新起步。参考位置与真实反馈的距离有上限；每条轨迹仍在 0.12 s 后结束。手动长动作也分段生成。

## 接口与保护

| 接口 | 内容 |
|---|---|
| `/target/status` | 阶段三的目标估计及采集时间 |
| `/aim/command` | pan/tilt 提议，不直接控制关节 |
| `/aim/status` | 估计目标、指向误差、目标年龄和限制状态 |
| `/aim/markers` | RViz 灯光方向箭头与模式文字 |
| `/aim/set_enabled` | `std_srvs/SetBool`，自动/手动切换 |
| `/mast/move_manual` | `lighting_aim_interfaces/MoveMast`，手动关节动作 |
| `/mast/move_lift` | `lighting_aim_interfaces/MoveLift`，保持自动瞄准并改变 lift |
| `/mast/status` | 模式、跟踪/保持/急停状态、`lift_busy`、目标高度和请求完成结果 |
| `/mast_controller/joint_trajectory` | 本阶段仅由云台管理器发布 |
| `/teleop/cmd_vel` | 键盘驱动底盘，与自动灯头控制独立 |

参数集中在 `config/stage4.yaml`：自动计算 20 Hz；管理器使用墙钟 20 Hz 检查。目标允许的最大年龄 0.5 s、自动指令 0.30 s、关节反馈超时 0.5 s。过期、非有限数值、错误坐标系和越界指令不执行。pan 指令上限 0.75 rad/s、tilt 0.55 rad/s，且不超过模型限制。

- 标签消失时保持当前位置，不主动搜索；重新出现且仍为自动模式时恢复 pan/tilt 跟踪。正在执行的升降请求会失败结束，不自动继续到旧高度。
- 如果只是图像/TF 数据短暂延迟，同样立即停止运动，但允许最多 0.6 s 的恢复窗口（`lift_resume_grace`）。及时收到新鲜有效目标后，从实际停止高度重新规划剩余升降，避免跳动；超过窗口仍未恢复则终止请求。明确报告标签消失时不等待这个窗口。
- `X` 急停切换到手动并保持。`C` 只解除急停，不恢复自动跟踪。
- 仿真暂停时墙钟保护仍工作，正在执行的手动或升降请求会失败结束。恢复仿真后，自动模式等待新鲜目标和反馈再恢复，旧升降目标不会恢复执行。
- 升降要求自动模式、目标新鲜且处于可瞄准范围；越界/非有限高度、重复升降请求会被拒绝。升降中触及指向关节限制、切到手动或急停都会中止本次升降。
- 手动动作执行期间不允许同时开启自动模式。仿真时钟倒退会关闭自动模式。
- 控制程序或反馈中断时，最后一段短轨迹结束后不再继续产生运动。

这是仿真软件保护。接入实物仍需硬件限位、机械急停和独立电机保护。

## 构建与验证

```bash
bash scripts/build.sh
bash scripts/test.sh
```

构建脚本先更新前面阶段，再构建本阶段。验收使用独立 ROS 域 84 和 Gazebo partition；测试结束关闭自己启动的进程。

- `tests/test_control.py`：解析几何、时间补偿、限速、轨迹衔接、模式切换、急停、升降请求与完成、数据延迟恢复、错误/过期输入和反馈中断。
- `tests/acceptance.py`：真实 Gazebo 物理、相机图像、键盘程序和关节反馈的端到端验收；包含全行程升降、升降与转弯同时进行、短暂暂停本测试的视觉进程以验证保持和恢复。
- `artifacts/acceptance_results.json`：逐项结果与误差测量。
- `artifacts/motion_samples.json`：指向误差、关节位置/速度、状态与时间序列。

验收误差由 **Gazebo 底盘真值 + 关节 TF + 已知标签世界坐标** 独立计算，未把控制器自己的视觉估计当作正确答案。RViz 的误差来自视觉估计，两者应区分。

2026-11-05 升降跟踪扩展实测：29 项单元测试通过；后台与 Gazebo/RViz 同时打开时，各 112 项集成检查全部通过。两种运行模式的记录分别保存为 `artifacts/headless_results.json` 和 `artifacts/gui_results.json`，模式与保护切换记录为 `artifacts/headless_state_events.json` 和 `artifacts/gui_state_events.json`。

共同基础回归：阶段二 47 项通过，阶段三 6 项单元测试与 60 项集成检查通过，结果副本保存为 `artifacts/stage2_regression_results.json` 和 `artifacts/stage3_regression_results.json`。阶段二首轮出现一次旧动作接口的目标响应超时；完整复测通过，未修改该接口或自动重发关节动作。首次记录保存在 `artifacts/regression_first_attempt.json` 和 `artifacts/regression_action_timeout.log`，若实物或演示中再次出现，需进一步检查 ROS 动作通信。

| 检查 | 后台仿真 | Gazebo + RViz |
|---|---:|---:|
| 原地从约 23.5° 偏差收敛 | 小于 2° | 小于 2° |
| 移动误差 RMS | 3.91° | 3.96° |
| 移动误差第 95 百分位 | 7.47° | 7.57° |
| 移动最大误差 | 8.00° | 8.23° |
| 移动期间有效目标样本比例 | 100% | 99.6% |
| 仅升降：升至 0.35 m 时最大误差 | 0.49° | 0.55° |
| 仅升降：降至 0 m 时最大误差 | 0.73° | 0.79° |
| 升降与转弯同时进行：误差 RMS | 4.92° | 5.11° |
| 升降与转弯同时进行：最大误差 | 9.44° | 9.67° |
| 所有受控动作的 pan 峰值速度 | 0.757 rad/s | 0.770 rad/s |
| 所有受控动作的 lift 峰值速度 | 0.136 m/s | 0.136 m/s |

移动测试通过真正的键盘程序执行前进、左转、右转和后退；转弯指令为 0.5 rad/s。升降测试使用 4 s 请求，升、降及同时转弯的目标有效样本均为 100%。误差主要发生在转弯过程中，停下后继续收敛。当前尚未针对更快底盘运动或真实硬件延迟调参。另验证了视觉短暂停顿后保持并平滑恢复、真实目标丢失中止升降、重新捕获不恢复旧升降目标、手动覆盖、越界拒绝、急停与复位、暂停恢复，以及长手动动作的反馈中断。

## 当前边界

- AprilTag 36h11、ID 0、黑框尺寸 0.32 m，默认位置 `(3.0, 0.6, 1.25)` m。
- 支持键盘前后行走和原地转向时保持指向；尚无自主绕行与 Nav2 避障。
- 标签须处于相机视野，所需角度须在 pan ±2.6 rad、tilt ±0.8 rad 内。超过范围会显示限制，丢失后保持；不能无限旋转底盘并保证始终看见标签。
- 升降目标由用户给定，尚未根据拍摄效果自动选择高度；暂无人体检测或遮挡后的预测搜索。射线用于指向验证，不模拟灯光照度或曝光。
- 换成实物需标定相机内参、相机与灯头外参、关节零位；实际里程计漂移会影响移动补偿。

接口与插值参考：[Humble Joint Trajectory Controller](https://control.ros.org/humble/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)、[Humble 轨迹表示](https://control.ros.org/humble/doc/ros2_controllers/joint_trajectory_controller/doc/trajectory.html)。

