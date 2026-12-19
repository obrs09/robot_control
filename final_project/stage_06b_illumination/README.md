# 阶段 6B：光束、落点与标签旁照明点

环境沿用 WSL Ubuntu 22.04、ROS 2 Humble 和 Gazebo Fortress。6B 复用前面各阶段的控制和 Nav2 包，新增代码单独放在本目录。默认只运行后台仿真服务器，不打开窗口。

## 功能和坐标

- 用“面对 AprilTag 时向右、向上多少米”指定照明点。默认向右 **0.15 m**、向上 **0.10 m**；正负值均可，`0, 0` 表示标签中心。
- 照明点位于标签所在平面的延伸面上。向上方向为机器人竖直方向投影到标签平面；当前平地仿真中等同于世界竖直方向。标签近似水平时该定义不稳定，会拒绝计算。
- 底盘仍以 **AprilTag 中心**定位和规划有限正面圆弧。只有灯头瞄准输入改为照明点。
- 显示实际 `light_frame` 的 +X 光轴、半透明光锥、光轴与标签平面的实际交点、光斑边界、指定点，以及两点之间的误差。
- 当前半角默认 **5°**；在 2 m 垂直照射距离处，光斑直径约 0.35 m。斜射时按圆锥射线与平面求交，显示变形的轮廓。

颜色：青色为光束，黄色为实际落点及覆盖轮廓，绿色为指定照明点，橙红线为落点偏差。

这是**几何显示**：没有光照强度、照度、真实阴影和光路遮挡计算；底盘雷达避障不等于光束避障。平面延伸面在标签旁不一定对应实体表面，也不能将此落点当作真实物体表面深度。Gazebo 中保留已有场景，新图形通过 RViz Marker 显示。

## 后台使用

在 WSL 的 Ubuntu 终端执行：

```bash
cd /mnt/e/e/7730/final_project/stage_06b_illumination
bash scripts/start.sh
bash scripts/status.sh
```

可以关闭当前终端，保持 Windows 和 WSL 运行即可。启动进程通常需要 20–60 秒完成传感器及 Nav2 准备；`process_running` 只代表启动器存活。设置照明点成功，说明当时目标、底盘和绕行状态满足设置条件。

```bash
# 底盘停止、绕行空闲、标签可见时设置；单位为米
bash scripts/point.sh --right 0.15 --up 0.10

# 回到标签中心
bash scripts/point.sh --right 0.0 --up 0.0

# 示例：恢复偏移，升降时保持自动瞄准
bash scripts/point.sh --right 0.15 --up 0.10
bash scripts/mast.sh --lift 0.25 --duration 4 --keep-aim

# 在初始场景从标签正面绕行 50°，保留障碍让 Nav2 绕开
bash scripts/orbit.sh start --radius 2 --speed 0.15 --angle 50 --direction ccw
bash scripts/orbit.sh status

# 结束并清理本次后台仿真
bash scripts/stop.sh
bash scripts/status.sh
```

每一方向限制为 ±0.25 m，合成偏移不超过 0.30 m；范围是初步仿真的保守限制，并非相机视野保证。两个参数通过一次原子请求更新，不会只修改一半。绕行开始后或底盘仍在运动时拒绝切换照明点，请先停止再设置。若目标丢失、时间戳过期或变换不可用，图形会清除，瞄准和底盘继续使用原有失效保护。

绕行命令沿用 `scripts/orbit.sh`，参数用法与 [阶段 5B](../stage_05b_nav2/README.md) 相同。请使用 **6B 目录中的脚本**；它们默认使用独立 ROS 域 `63` 和 Gazebo 分区 `lighting_stage6b`，避免和旧阶段混用。可通过环境变量覆盖，但同一会话的全部命令必须一致。不要同时用相同域启动两套机器人。

`scripts/navigation.sh` 和 `scripts/obstacle.sh` 也已接入相同会话，支持原阶段的障碍状态、复位及摆放操作。已有阶段均已构建，本机无需重复构建；重新部署时先执行 `bash scripts/build.sh`，它会构建所依赖的前序 ROS 包。6B 是独立 Python 模块，由入口脚本设置路径，不复制或覆盖旧控制器。

需要以后手动看图时，先停止后台会话，再执行：

```bash
bash scripts/run_sim.sh gui:=true rviz:=true
```

RViz 已配置 `Illumination Beam and Footprint` 图层。本次测试不执行上述带窗口命令。单独执行 `run_sim.sh` 仍然不打开窗口，但占用当前终端，退出时按 Ctrl+C。

## 模块与接口

| 模块 | 作用 |
|---|---|
| `lighting_illumination/target_math.py` | 平面右/上坐标、偏移范围、时间戳和静止条件 |
| `lighting_illumination/target_node.py` | `/target/status` → `/lighting/target`，供灯头瞄准 |
| `lighting_illumination/beam_geometry.py` | 实际光轴和圆锥边界与平面求交 |
| `lighting_illumination/beam_node.py` | 时间对齐、光束/光斑 Marker、误差和失效清除 |
| `lighting_illumination/point_cli.py` | 照明点原子设置命令 |
| `lighting_illumination/background.py` | 后台启动、状态、按进程身份停止与清理 |
| `lighting_illumination/headless_test.py` | 独立真值验收、原有导航/升降联动与故障测试 |
| `lighting_illumination/report.py` | 无窗口生成 PNG 图和 HTML 报告 |
| `launch/stage6b.launch.py` | 组合旧阶段节点；只重映射瞄准节点的输入 |
| `config/illumination.yaml`、`config/stage6b.rviz` | 默认照明参数与可视化配置 |

`/lighting/target_status` 和 `/lighting/beam_status` 为保留的 JSON 状态；`/lighting/markers` 为 MarkerArray。原始标签和照明目标消息保留同一个真实图像时间戳，不能通过重复消息续期。beam 节点将同一帧的平面和照明点变换到 `odom`，与当前实际灯轴求交；失效状态中的点和误差为 `null`。

主要 beam 状态字段：`valid`、`reason`、`source_stamp_ns`、`frame_id`、`origin`、`axis`、`hit`、`desired_point`、`plane_center`、`plane_normal`、`position_error_m`、`pointing_error_rad`、`half_angle_deg`、`footprint_ring`。半角等光束配置在启动时读取，修改配置文件后重新启动；越界或不稳定的几何会报无效，不生成虚构落点。

## 测试和结果

```bash
cd /mnt/e/e/7730/final_project/stage_06b_illumination
bash scripts/test.sh
```

脚本先跑单元测试，再启动独立无窗口仿真，最后保存 HTML、PNG、CSV 和 JSON。仿真使用单独 ROS 域 `164` 和随机 Gazebo 分区，结束后清理测试进程。不要同时启动两次测试。

实际落点误差使用 **Gazebo 底盘真值 + 同时刻的关节变换 + 已知世界目标平面**独立计算，不直接把生产节点发布的误差作为验收真值。测试包含正负偏移、中心复位、参数拒绝、升降与 Nav2 绕障联动、目标中断后的图形清除和停车，以及恢复后不会自动继续运动。

结果位置：`artifacts/tests/<时间>/`。后台普通会话日志在 `artifacts/sessions/<时间>/`；不会自动弹出报告或图像。

2026-11-06 的最终验收：**35 项单元测试、96 项后台集成检查全部通过**，结果见 [HTML 报告](artifacts/tests/20261106-6b-final/index.html) 和 [原始结果](artifacts/tests/20261106-6b-final/result.json)。另已验证后台启动、照明点命令、状态查询和停止清理。

| 本次仿真指标 | 实测结果 |
|---|---:|
| 四组静止配置的最大落点误差，稳定后测量 | 2.00 mm |
| 导航及升降期间的最大指向误差 | 3.96° |
| 导航及升降期间的落点误差，平均 / 最大 | 9.56 / 21.63 cm |
| 导航期间原始标签可见率 / 光束显示有效率 | 100% / 100% |
| 独立真值测量覆盖率 | 99.92% |
| 障碍与底盘的最小几何间隙 | 0.411 m |
| 50° 请求的实测绕行角度 | 51.12° |
| 定位中断到停车的实际耗时 | 0.40 秒 |
| 清理后本次仿真遗留进程 | 0 |

这是一组完整功能验收，不是重复实验的统计结论。移动中的误差高于静止误差，后续 6C 可针对转向、升降和观测延迟继续优化。首次试验的 50° 绕障与照明已通过，但断流测试所选反向短弧终点靠近障碍，被导航拒绝；保留其记录用于追溯。最终试验改为在安全正面范围内继续 10° 后注入断流，未修改或放宽生产导航保护。
