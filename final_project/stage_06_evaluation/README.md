# 阶段 6A：后台实验与性能评估

在现有阶段 5B 上增加独立评估模块。自动启动无窗口的 Gazebo 服务和 ROS 节点，调用已有绕行、升降、停止接口；每次实验重新创建场景。仍使用静止单面 AprilTag、正面有限角度绕行，沿用阶段 5B 的导航、灯头和保护逻辑。

**不会打开 Gazebo、RViz、浏览器或图表窗口，不需要操作桌面、鼠标或真实键盘。** 图像传感器和雷达仍在后台工作，因此仍会使用 CPU 和内存。一次只运行一个实验，批次禁止重复启动；Linux 进程优先级降低一级（nice +5）。这不是 CPU 使用率硬限制。

## 启动、查看与停止

在 WSL 的 **Ubuntu** 终端运行：

```bash
cd /mnt/e/e/7730/final_project/stage_06_evaluation
bash scripts/start.sh
```

默认 12 个场景，每个重复 3 次，共 36 次。命令很快返回；之后可以关闭当前终端。请保持 Windows 和 WSL 运行，休眠、关机或 `wsl --shutdown` 会中断任务。批次结束后自动关闭它创建的所有仿真进程，不留下待机演示。

```bash
bash scripts/status.sh   # 当前实验、进度、CPU 和内存
bash scripts/stop.sh     # 停止本批次，保留已经得到的数据
```

停止请求会先取消当前试验并清理其进程，通常需要数秒。`cancelled` 表示主动取消，不表示实验通过。每次启动产生独立的时间戳目录，不覆盖之前的结果。

状态查询默认使用简短文字；需要程序读取时可加 `--json`。

只运行某些场景或改变重复次数：

```bash
bash scripts/start.sh --cases clear_default,static_obstacle --repeats 1
bash scripts/start.sh --cases lift_detour,tag_loss --repeats 3
```

`--cases` 使用英文场景名称，逗号之间不要留空格。`--suite /绝对路径/实验配置.yaml` 可指定另一份配置；半径、速度、角度和初始位置仍须满足阶段 5B 的约束。当前初始位置下，默认逆时针角度范围有效，直接改成顺时针 60° 会被拒绝。

查询以前的批次：

```bash
bash scripts/status.sh --run 批次ID
bash scripts/report.sh --run 批次ID   # 已结束批次重新生成图表
```

每个批次的报告是 `artifacts/runs/批次ID/summary.html`。程序只生成文件，不自动打开它。可在 Windows 项目目录中手动打开报告，或用 Excel 查看 `summary.csv`。

## 实验场景

配置位于 `config/suite.yaml`。默认半径 2 m、速度 0.15 m/s、逆时针 60°。

| 场景名称 | 内容 | 预期结果 |
|---|---|---|
| `clear_default` | 默认无障碍绕行 | 到达终点并停止 |
| `clear_slow` | 0.10 m/s、30° | 到达终点，记录速度变化对误差的影响 |
| `clear_radius` | 半径 2.5 m、40° | 到达另一组半径/角度终点 |
| `static_obstacle` | 默认圆弧上的静态方块 | 绕开并到达终点 |
| `shifted_obstacle` | 方块改到目标正面 8° 位置 | 绕开并到达终点 |
| `dynamic_obstacle` | 进入圆弧、已经运动后放入方块 | 持续规划并绕开 |
| `lift_detour` | 绕障时将 lift 从 0 升至 0.25 m | 升降与底盘移动重叠，保持瞄准并完成绕行 |
| `blocked_sector` | 墙体挡住整个允许绕行区域 | `no_safe_front_path` 停车；移墙后不自动重启 |
| `tag_loss` | 行驶时将标签转到背面，再恢复 | 检测标签不可见并停车；恢复瞄准，不恢复旧导航 |
| `scan_loss` | 暂停本次实验的雷达适配进程 | 停车，恢复并复位后仍不自动重启 |
| `manual_takeover` | 向现有键盘接管接口发送接管事件 | 取消导航并保持停止；不操作物理键盘 |
| `emergency_stop` | 行驶时触发现有软件急停，再复位 | 底盘停止，重新开启瞄准后仍不自动导航 |

“动态障碍”在本阶段表示行驶中加入一个固定障碍，不是移动行人的轨迹预测。全封路和故障实验的正确停车记录为 `expected_stop`；常规实验到达终点记录为 `reached_goal`。两者都可通过各自场景，但报告分别统计。

## 数据与指标

每次实验保存：

| 文件 | 内容 |
|---|---|
| `case.json` | 本次场景参数及重复编号 |
| `samples.csv` | 底盘真值、指向误差、半径/角度、障碍间距、lift/pan/tilt、最终速度、视觉有效性 |
| `resources.csv` | 实验进程树 CPU、RSS、进程数量、是否出现查看器 |
| `events.jsonl` | 状态变化、请求和故障注入时刻 |
| `plans.jsonl` | 实际 Nav2 路径及坐标系 |
| `result.json` | 逐项检查、结果分类、停止原因及统计指标 |
| `simulation.log` / `worker.log` | 仿真与验收日志 |

批次级保存 `summary.csv`（逐次结果）、`summary.json`（按场景统计）、`summary.html`、`overview.png` 和主要任务的 `trajectories.png`。图中保留重复试验散点；HTML 表格会标记失败。失败和取消的原始数据也保留，缺失测量使用空值，不写成零误差。

`suite.json` 固定本批参数，`environment.json` 记录 Python、Nav2 等环境信息、CPU/WSL 内存规模、通信实现及相关源码 SHA-256，便于后续比较。

统计口径：

- **灯头误差**：Gazebo 底盘真值与同一仿真时刻的 `base_link → light_frame` 组合，计算实际灯轴与目标方向夹角。采样约 20 Hz（墙钟），为等待 TF 到达使用约 80 ms 延后的真值；记录实际测量时间。控制器不读取这些真值。
- **覆盖率**：有效指向测量数 / 运动阶段采样总数。测量失败保留原因，不能被静默剔除后宣称高精度。
- **运动阶段**：从请求接受后到任务结束，包含接近圆弧和转向；排除启动、布置场景和任务后的保持段。
- **半径偏差**：只统计进入圆弧后的采样。无障碍时用来评价圆弧保持，绕障时用来描述主动向外偏移，两者分别比较。
- **间距**：底盘中心到最近障碍矩形边界的距离，减去 0.34 m 保守底盘包络半径。包括场景内的测距墙及临时封路墙。
- **停止响应**：从故障/接管注入事件到导航不再活动且最终速度为零的墙钟时间，包含注入命令的通信开销。随后再用真值位移检查底盘保持停止。
- **CPU**：实验采集进程及其全部子进程，100% = 占满一个逻辑核。例如 900% 约为 9 个逻辑核，不代表整台 28 核 WSL 的 900%。
- **内存**：上述进程 RSS 总和，共享页可能重复计算；不是 Windows 任务管理器里的整个 WSL 占用。
- **实时率**：运动阶段仿真时间 / 墙钟时间。资源统计覆盖启动和任务，进程清理结束后不再采样。

常规任务验收包括：终点半径误差 < 0.15 m，扫过角度误差 < 4°，全过程正面角度绝对值 < 44°，最小间距 > 0.15 m，标签有效比例 > 97%，真值指向测量覆盖率 > 95%。本阶段通用指向误差上限为 12°，与既有导航输入门控尺度一致；同时报告实际均值、95% 分位和最大值，供 6C 调优。原有 5B 的 8° 场景验收没有修改。

## 模块组织

```text
stage_06_evaluation/
├── config/suite.yaml           场景与重复次数
├── lighting_evaluation/
│   ├── cli.py                  后台启动、状态、停止入口
│   ├── batch.py                串行调度和隔离通信域
│   ├── trial.py                单次场景、动作与验收
│   ├── recorder.py             ROS 数据与同步真值采样
│   ├── metrics.py              独立几何与统计计算
│   ├── resources.py            进程树 CPU / 内存采样
│   ├── processes.py            进程身份验证与清理
│   ├── environment.py          环境与源码记录
│   ├── config.py               实验参数验证
│   └── report.py               离线 CSV / HTML / PNG
├── scripts/                    常用命令
├── tests/                      评估逻辑单元测试
└── artifacts/runs/             各批次独立结果
```

评估器是一个独立 Python 模块，通过 ROS 接口复用前面阶段，无需增加重复的机器人控制包。每次使用独立 ROS 域和 Gazebo partition；只允许一个 6A 批次运行。进程识别采用 Linux 启动时钟计数与 boot ID，避免 WSL 校准系统时间后误判 PID。停止和故障注入会验证进程身份。

## 依赖与验证

本机已经具备依赖。另一台 Ubuntu 22.04 先完成阶段 5B，并安装系统 Python 的 `python3-numpy python3-scipy python3-yaml python3-matplotlib python3-psutil`。所有脚本使用 `/usr/bin/python3 -s`，避免用户目录内 NumPy 与 ROS/Matplotlib 版本冲突。

需要重新构建前面阶段时运行 `bash scripts/build.sh`。评估模块自身由 Python 直接加载。

```bash
bash scripts/test.sh       # 指标、配置、身份验证、报告分类单元测试
bash scripts/start.sh      # 完整后台仿真实验
```

2026-11-06 最终批次 **`20261106-114323-075a88`** 已完成：**12 个场景 × 3 次 = 36/36 通过**。其中 21 次正常导航到达终点，15 次在封路或故障条件下按预期停车。14 项单元测试、16 项后台任务管理检查和 186 项落盘数据核查全部通过。结束后再次检查，本批次没有遗留仿真进程。

可直接查看 [完整 HTML 报告](artifacts/runs/20261106-114323-075a88/summary.html)、[逐次 CSV](artifacts/runs/20261106-114323-075a88/summary.csv)、[统计 JSON](artifacts/runs/20261106-114323-075a88/summary.json) 和 [数据核查记录](artifacts/runs/20261106-114323-075a88/audit.json)。

| 本批次指标 | 实测结果 |
|---|---:|
| 正常导航实验的最大灯头指向误差 | 7.17° |
| 全部实验最小底盘包络至障碍间距 | 0.391 m |
| 单次实验最低有效指向测量覆盖率 | 99.70% |
| 标签丢失后软件停止响应最大值 | 0.581 s |
| 雷达中断后软件停止响应最大值 | 约 0.48 s |
| 接管 / 急停后软件停止响应最大值 | 均约 0.05 s |
| 各实验进程树平均 CPU | 约 7.75–9.46 个逻辑核 |
| 进程树 RSS 总和峰值 | 1653 MiB，约 1.61 GiB |
| 正常导航的仿真实时率 | 0.933–0.953 |

本机 WSL 提供 28 个逻辑核。该完整批次总耗时约 40 分钟；单个短批次可用 `--cases` 和 `--repeats` 缩小范围。以上是固定场景下的有限次数仿真结果，不能代替真实底盘、不同障碍布置或移动行人的验证。

![36 次重复实验指标](artifacts/runs/20261106-114323-075a88/overview.png)

![四个典型场景的实际轨迹](artifacts/runs/20261106-114323-075a88/trajectories.png)

后台任务管理的独立验收已经通过 16 项检查，覆盖启动命令退出后继续运行、重复启动拒绝、查询运行状态、实际行驶中停止、取消结果保留、所有子进程退出、无查看器、重复停止和离线报告重生成，记录在 `artifacts/control_acceptance.json`。

完整批次结束后，可对落盘证据再做一次独立检查：

```bash
source scripts/common.sh
/usr/bin/python3 -s tests/audit_run.py artifacts/runs/批次ID
```

该检查核对重复次数、采样行数、真值与 TF 测量时间、无查看器、进程清理及报告链接，输出批次内的 `audit.json`。开发过程中取消或失败的试运行仍保留，正式结果以明确记录的最终批次为准。
