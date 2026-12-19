# 最终演示流程与讲稿（阶段 6D）

建议讲解约 8 分钟。默认使用已经保存的报告和结果图；所有下面的运行命令均不打开 Gazebo、RViz 或 PDF 窗口。现场需要显示时，由演示者自行打开报告。当前成果是仿真原型，实物底盘、升降机构、电机与灯具尚未确定。

## 1. 八分钟讲解顺序

| 时间 | 展示内容 | 建议讲法 | 要说明的边界 |
|---|---|---|---|
| 0:00–1:00 | 报告第 1、3 页，机器人示意图 | “底盘负责改变照明位置，升降杆改变灯的高度，pan/tilt 保持灯头指向指定点。” | 这是模型，不是已经购买或装配的实物。 |
| 1:00–2:00 | 第 2、4 页，系统框图和流程图 | “相机定位 AprilTag；Nav2 在标签正面规划绕障路径；雷达和超时保护决定底盘能否继续运动。” | 只做有限角度绕行，不能绕到单面标签背后。 |
| 2:00–3:00 | 原地升降章节 | “照明点在标签右侧 15 cm、上方 10 cm。改变 lift 时，pan/tilt 自动补偿。” | 右/上是面向标签时的方向，导航中心仍是标签。 |
| 3:00–4:30 | 绕障并升降章节，第 8 页轨迹 | “请求半径 2 m、速度 0.15 m/s、50° 正面圆弧；有障碍时向外绕开，灯持续跟踪。” | 绕障中不要求轨迹严格保持圆形；到终点停车。 |
| 4:30–5:30 | 目标丢失和恢复章节 | “定位输入中断后，光束标记失效，底盘停车；数据恢复也不会自动继续旧任务。” | 这是软件保护测试，不是实物急停认证。 |
| 5:30–7:00 | 第 7 页误差柱状图和逐次结果 | “同样的请求下，移动升降 RMS 从 11.05 cm 降到 1.45 cm，原地升降从 2.62 cm 降到 0.40 cm。” | 每种模式、每种运动仅两次；两个改动一起测试，未做独立消融。 |
| 7:00–8:00 | 第 9 页限制和下一步 | “仿真验证完成，下一步需要确认实验室硬件、标定相机与机构，再验证载荷、速度和停车。” | 光束是几何投影，不是亮度或阴影仿真。 |

英文开场可用：

> This project demonstrates a mobile lighting robot that moves around a stationary visual target while keeping its lamp aimed at a selected point. The current implementation is a ROS 2 and Gazebo simulation prototype.

## 2. 一条命令后台复演

在现有 **WSL 的 Ubuntu 22.04** 中执行；PowerShell 先输入 `wsl -d Ubuntu`。

```bash
cd /mnt/e/e/7730/final_project/stage_06d_final_presentation
bash scripts/rehearse.sh
```

脚本依次启动三个全新的仿真：`static_lift`、`orbit_lift`、`safety`。通常需要数分钟，终端会显示通过/失败，不会弹出窗口。每章自动停止自己的仿真。默认建立新的 `artifacts/rehearsal-日期时间/`，保留 JSON、CSV 和日志，最后生成 `summary.json`。

本次已完成的记录位于 [rehearsal-final/summary.json](../artifacts/rehearsal-final/summary.json)：

| 章节 | 检查 | 本次复演测量 |
|---|---:|---|
| 原地升降 | 46/46 | 落点 RMS 0.365 cm；峰值 0.704 cm |
| 绕障并升降 | 40/40 | 落点 RMS 1.476 cm；峰值 8.083 cm |
| 定位丢失、恢复和急停复位 | 37/37 | 输入中断至停车 0.394 s；恢复不自动重启 |

这三章是新做的演示复演，**不加入**报告第 7 页的两轮正式对照统计。保护章节暂停并恢复本次仿真的定位进程，以测试输入中断；它不是拿手遮挡摄像头的实物实验。

不要同时运行两个 `rehearse.sh`；它们使用同一个隔离 ROS 域 166。已有工作区必须完成构建；需要重建时先在 `stage_06c_tracking_optimization` 中执行 `bash scripts/build.sh`。

## 3. 手动分步演示（仍在后台）

以下命令在 **6D 目录**执行，复用 6C 域 64 的普通后台会话。不要同时另开旧阶段的同域仿真。

### 准备与照明点

```bash
bash scripts/demo.sh start
bash scripts/demo.sh status
```

`process_running` 只表示启动器存活；通常还需 20–60 秒等待相机、雷达和控制器准备。随后设置照明点，并检查是否返回 `accepted: true`：

```bash
bash scripts/demo.sh point --right 0.15 --up 0.10
bash scripts/demo.sh orbit status
```

若提示目标或状态尚未就绪，等输入恢复后再发命令。偏移点只能在底盘静止、绕行空闲时修改；不要把“拒绝运动中修改”当作程序故障。

### 原地升降

```bash
bash scripts/demo.sh mast --lift 0.25 --duration 4 --keep-aim
bash scripts/demo.sh mast --lift 0.00 --duration 4 --keep-aim
```

等待第一条完成，再执行第二条。说明升降时 pan/tilt 会持续补偿；灯照的是偏移点。`--keep-aim` 保持自动瞄准，不能同时手动指定 pan/tilt。

### 绕障时同时升降

先放置普通障碍、移开用于“完全堵路”测试的墙：

```bash
bash scripts/demo.sh obstacle unblock
bash scripts/demo.sh obstacle place
bash scripts/demo.sh orbit start --radius 2 --speed 0.15 --angle 50 --direction ccw --no-wait
bash scripts/demo.sh orbit status
```

`--no-wait` 让命令在请求被接受后返回，方便在机器人运动时再发 lift 命令。观察 `orbit status`，等进入路径跟随且底盘开始运动后执行：

```bash
bash scripts/demo.sh mast --lift 0.25 --duration 4 --keep-aim
bash scripts/demo.sh orbit status
```

到达有限角度终点后，底盘应停止，灯头继续保持目标。若要重复完整 50° 演示，停止并重新启动一个新会话，恢复起点；不要在当前端点盲目追加 50°，那可能越过允许的标签正面区域。

### 停止

只结束绕行、保留仿真和瞄准：

```bash
bash scripts/demo.sh orbit stop
```

结束整个普通后台会话：

```bash
bash scripts/demo.sh stop
bash scripts/demo.sh status
```

停止是异步清理；状态最终应为 `stopped` 且 `cleanup_survivors` 为空。目标丢失、急停和复位的完整保护演示使用前面的自动复演，避免手动管理仿真内部进程。

## 4. 结果怎么解释

- **RMS** 表示整段运动中的典型误差水平；正式 6C 数据按仿真时间加权。报告柱状图是两次运行 RMS 的均值，峰值取两次中较大值。
- **不是靠“显示误差”自证正确**：评估使用 Gazebo 底盘真值、同一时刻关节 TF 和已知目标平面独立重建实际光轴；生产控制器不使用真值。
- **6A 的 36/36 通过**包括 21 次到达目标与 15 次按预期停车，不能说成 36 次都成功绕行。
- **6B 的毫米级静态误差**和 **6C 的移动厘米级 RMS**属于不同条件，不能直接比较成同一个场景。
- 6C 改善约 86.9% / 84.8%；实测底盘平均速度并未降低，但闭环路径和耗时不完全一致。
- 记录的 lift 初始化速度和少量动态峰值超过名义规划速度；尚不能声称真实执行器已经通过严格速度认证。

## 5. 演示出现异常时

| 现象 | 操作 |
|---|---|
| 启动了但服务暂不可用 | 等待传感器就绪，检查 `demo.sh status` 中对应会话的日志。 |
| `no_safe_front_path` 或正面区域拒绝 | 展示停车行为；核对是否在上一圈端点追加请求。需要复演时新开会话。 |
| 灯或目标状态失效 | 先停止绕行，等待有效目标；按需显式复位/重新请求，不强行继续。 |
| 演示时间不足或本机负载过高 | 使用本次已通过的 JSON、报告图和逐次结果表讲解，明确标注为保存的实验数据。 |
| 不希望占用屏幕 | 保持当前默认后台模式。报告和图片只在你主动打开时显示。 |

## 6. 给教授前最后核对

核对报告中的作者名、课程提交要求、日期和硬件范围；当前未提供课程编号、报告模板或额外格式要求，因此没有编造这些字段。报告正文为英文，引用 4 项直接相关的论文/官方文档，全文按最终实际实现撰写，不沿用提案中的 DWA/TEB、完整环绕或真实硬件已完成等表述。
