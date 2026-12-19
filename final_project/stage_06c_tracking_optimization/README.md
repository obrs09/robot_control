# 阶段 6C：移动与升降时的照明跟踪优化

本阶段保留 6B 的照明点设置、光束和光斑显示，新增独立的运动补偿模块。前序阶段的代码、物理增益、底盘速度和关节限位不变；默认无窗口运行。环境继续使用 WSL Ubuntu 22.04 / ROS 2 Humble / Gazebo Fortress。

## 优化内容

6B 的数据表明，灯头位置跟随存在约 **0.23 秒**滞后。主要来源是 0.12 秒轨迹窗口、模拟位置伺服响应和指令采样；目标在图像时间转换到 odom 后已经保持稳定，因此本阶段保留原视觉滤波。

| 参数与行为 | baseline：6B | optimized：6C |
|---|---:|---:|
| 瞄准计算频率 | 20 Hz | 50 Hz |
| MastManager 短轨迹窗口 | 0.12 s | 0.05 s |
| 根据实测底盘与 lift 速度预先补偿 | 无 | 0.16 s |
| 单次补偿角上限 | 无 | ±0.15 rad |
| 仿真位置伺服增益 | 0.1 | 0.1 |
| 控制器更新率 | 100 Hz | 100 Hz |
| 绕行请求速度、物理速度与关节行程限制 | 原值 | 原值 |

补偿使用实际里程计速度和 lift 关节速度，在短时间内预测灯头相对于静止目标的位置变化，再计算所需 pan/tilt。平面运动使用 SE(2) 恒定速度积分，升降使用实际 lift 速度。预测时域限制在 0–0.25 秒，不能无限向前推演。

Gazebo 当前版本的位置控制实现可见 [gz_ros2_control 0.7.21 源码](https://raw.githubusercontent.com/ros-controls/gz_ros2_control/0.7.21/gz_ros2_control/src/gz_system.cpp)：位置误差经比例系数与更新率转换为速度。保留此物理响应，避免通过改变模拟器响应使对比失去意义。

## 模块和安全行为

| 文件 | 职责 |
|---|---|
| `analysis/diagnosis.py` | 从已有 6B 真值记录估计跟随滞后 |
| `lighting_tracking_optimization/prediction.py` | 纯数学运动预测、角度连续性和补偿限制 |
| `lighting_tracking_optimization/compensator_node.py` | 对齐原始瞄准指令和状态，检查实际速度时效，发布有界补偿 |
| `config/tracking.yaml` | 预测时域、补偿上限和超时参数 |
| `launch/stage6c.launch.py` | 复用 6B 组合启动，选择 baseline / optimized |
| `lighting_tracking_optimization/evaluation.py` | 独立真值采样、升降/绕障对照和失效保护验收 |
| `lighting_tracking_optimization/report.py` | 重复试验汇总、前后误差图、HTML 报告 |
| `lighting_tracking_optimization/provenance.py` | 保存代码 SHA-256、已安装软件版本和试验顺序 |
| `lighting_tracking_optimization/background.py` | 后台会话启动、查询与按进程身份清理 |

优化模式下，原 AimController 的指令改发到 `/aim/reference`，补偿节点是 `/aim/command` 的唯一发布者。原 MastManager 继续独占执行器话题；补偿节点不会绕过手动模式、急停、关节限位和最终速度限制。

`/aim/status` 保留当前实际跟踪误差和真实目标，导航与显示不使用预测点来掩盖误差。补偿状态单独发布到 `/tracking/status`，包含预测量、输入年龄和运行方式：

- `predictive`：输入新鲜、有限且一致，执行短时补偿。
- `fallback`：里程计、关节速度或 pivot 变换缺失/过期，退回仍然新鲜的原始瞄准指令，不继续使用旧速度预测。
- `invalid`：原始指令、目标或配对状态无效/过期，发布无效指令，原控制保护接管。重复消息不能延长时效，模拟时钟暂停时仍有实际时间看门狗。

原始相机时间戳和瞄准指令时间戳均保留；超前的错误时间戳被拒绝，后续正常帧可以恢复。参数在启动时读取，修改后重新启动。

## 后台使用

在 WSL Ubuntu 执行：

```bash
cd /mnt/e/e/7730/final_project/stage_06c_tracking_optimization
bash scripts/start.sh
bash scripts/status.sh

# 等待传感器准备完成，底盘静止、目标可见时设置
bash scripts/point.sh --right 0.15 --up 0.10

# 升降或绕行，灯头自动补偿
bash scripts/mast.sh --lift 0.25 --duration 4 --keep-aim
bash scripts/orbit.sh start --radius 2 --speed 0.15 --angle 50 --direction ccw

# 查看状态或停止本次后台仿真
bash scripts/orbit.sh status
bash scripts/stop.sh
```

普通后台会话默认使用 ROS 域 **64**、Gazebo 分区 `lighting_stage6c`；请使用本目录的命令，避免混用旧阶段会话。`process_running` 只表示启动器存活，模型和传感器通常还需 20–60 秒准备。可关闭终端，保持 Windows 和 WSL 运行。

`bash scripts/run_sim.sh` 是不打开窗口的前台终端入口，Ctrl+C 结束。需要手动显示时可添加 `gui:=true rviz:=true`；本次自动测试不调用此模式。要重现原控制方式可指定 `mode:=baseline`，默认 `mode:=optimized`。

## 对照验收

```bash
cd /mnt/e/e/7730/final_project/stage_06c_tracking_optimization
bash scripts/test.sh
```

固定场景，分别运行 baseline / optimized，各重复两次，第二次交换执行顺序：

1. **底盘移动并升降**：半径 2 m、速度 0.15 m/s、50° 标签正面绕障，移动中 lift 升至 0.25 m，要求 4 秒。
2. **底盘静止时升降**：lift 从 0 升至 0.30 m，再降至 0.05 m，每段要求 3 秒；分别记录上升和下降。
3. **优化模式保护检查**：行驶中断开定位，检查光束清除、停车、恢复不自动重启；检查急停、复位仍保持手动，以及显式启用后的恢复。

每次启动新的无窗口仿真，用独立 ROS 域 165 和随机 Gazebo 分区；结束自动清理。不要同时启动两次对照套件。首次部署需要构建依赖时执行 `bash scripts/build.sh`，现有工作区已构建。

误差仍由 **Gazebo 底盘真值、同一时刻关节 TF 和已知世界目标平面**独立计算，不取生产节点的误差作为验收真值。按仿真时间加权，避免运行快慢和重复时间戳影响结果；另外保留相同绕行角度区间的指标。RMS 表示均方根误差，反映整段跟踪表现；峰值包含转向和升降的瞬态。

试验 CSV、JSON、节点诊断和日志均在 `artifacts/`。报告不会自动打开。试运行放在 `artifacts/pilot/`，本次正式验收只汇总 `artifacts/validation/`，两者不会混用。默认再次运行 `test.sh` 会建立新的带时间目录；`environment.json` 保存源代码摘要和环境版本。

## 适用范围

预测假设目标在世界中静止，底盘在平地短时恒定速度运动；针对当前仿真平台调节的时域不能直接视为真实电机参数。光束与落点仍是 6B 的几何投影，不包含真实亮度、阴影和光路遮挡。本阶段没有用降低底盘请求速度来换取精度。

## 2026-11-06 验收结果

**45 项单元测试、9 次后台试验、373 项集成检查全部通过**。另已验证普通后台启动、重复启动拒绝、偏移点设置及停止入口。正式结果见 [HTML 报告](artifacts/validation/index.html)、[汇总 JSON](artifacts/validation/summary.json) 和各次试验的 CSV/JSON/日志。

下表 RMS 是每种模式两次运行的 RMS 均值；峰值取两次中较大值。移动场景包含入场、绕障、转向和升降瞬态。

| 场景 | 6B RMS | 6C RMS | RMS 降低 | 6B / 6C 最差峰值 |
|---|---:|---:|---:|---:|
| 移动绕障并升降 | 11.05 cm | 1.45 cm | 86.9% | 21.80 / 8.17 cm |
| 原地升降，上升及下降 | 2.62 cm | 0.40 cm | 84.8% | 4.03 / 0.72 cm |

两种模式均请求 0.15 m/s 和相同升降距离/时长；本次优化后平均实测底盘线速度约为基线的 1.043 倍，精度改善不是通过降低请求速度获得。路径和实际耗时存在小幅闭环差异，报告完整披露；这两次重复不是统计显著性或真实硬件精度证明。

定位中断到停车约 **0.445 秒**；恢复后不自动重启底盘。急停进入手动、复位不自动启用、显式启用后恢复均已验证。九次试验没有打开查看器，结束后均无本次遗留进程。

额外 [速度审计](artifacts/validation/velocity_audit.json) 区分了规划速度与模拟器硬限制：现有 Gazebo lift 在初始化时出现约 0.248 m/s 的瞬时反馈，在升降时有约 0.151–0.155 m/s 的短时峰值，两种模式均可出现。因此本次限位验收指关节行程、指令边界及既有保护，不是实际硬件的严格速度认证；前序阶段为绕开 DART 问题保留的 lift 模拟速度上限没有修改。

执行记录见 [execution_notes.json](artifacts/validation/execution_notes.json)：八次性能试验完成后，剩余保护试验独立执行，再统一核查九次结果；控制器配置在正式试验期间保持一致。
