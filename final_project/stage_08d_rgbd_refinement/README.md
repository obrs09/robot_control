# 阶段 8D · 校正 RGB-D 人体定位与跟随间距

8C 的直线实录显示，目标间距为 2.35 m 时，底盘平均靠近了 8.86 cm。逐帧对照发现，该段从背后观察人物时，估计的人车水平间距平均比真实值大 9.66 cm，躯干参考点平均偏低 6.22 cm。斜侧面观测还带有不同方向的横向偏差。[8C 原始记录](../stage_08c_person_follow/artifacts/runs/20261113-133801-a34fd5/straight/frames.jsonl)

## 定位模块

8D 沿用同步的 YOLO 检测框、相机内参、深度图和 8B 的前景提取。旧算法在可见躯干表面沿水平视线向内补偿固定 12 cm。8D 在头部、肩部和躯干的五个相对高度提取横截面，每条截面记录宽度、横向中点和五条竖带的深度中位数。各量在以相机视线为基准的水平坐标系中表达，并用观测身高归一化。[前景提取](../stage_08b_person_rgbd/lighting_person_rgbd/depth.py) · [深度轮廓与校正](lighting_rgbd_refinement/profiles.py)

在独立的原地转身场景中，第一圈的 176 帧按视角每 10° 分组。每组储存深度轮廓，以及旧估计点到模型实际躯干参考点的三维偏移。系数固定后，用同一站位的第二圈 174 帧验证，三维定位 RMS 从 9.81 cm 降至 0.77 cm。两条行走测试路线均在标定之后运行。[离线标定与验证](calibration/capture.py) · [本次标定记录](artifacts/calibration/20261113-134843-cf33f7/result.json)

运行时，定位节点按单帧实测的深度轮廓匹配四个相近视角，加权计算径向、横向和高度修正，再将结果送到原有 8C 跟随器。人物位置、模型朝向、行走路线和评分真值仅供造景、标定或独立评测使用。轮廓不完整或明显偏离标定范围时，该帧返回无效状态，沿用已有的观测过期停车逻辑。本配置在同一人物模型上标定，换体型、衣着或真实相机后的精度需单独验证。[运行时节点](lighting_rgbd_refinement/localizer.py) · [冻结的轮廓参数](config/torso_profiles.json)

## 在后台复现

WSL Ubuntu 22.04、ROS 2 Humble 与 Gazebo Fortress。默认依次进行直线原版、直线优化版、转弯原版和转弯优化版四次独立仿真。每场重新启动服务器、定位节点和跟随控制器。

```bash
cd /mnt/e/e/7730/final_project/stage_08d_rgbd_refinement
bash scripts/test_headless.sh
```

仅复测一条路线可用 `bash scripts/test_headless.sh --case straight` 或 `--case turn`。独立演示可用 `bash scripts/run_sim.sh walk:=turn`，默认选择优化版。加 `estimator:=baseline` 可运行 8C 原定位。发布的参数可直接使用，如需重做原地标定可执行 `bash scripts/calibrate.sh`。上述入口默认无窗口。[仿真入口](launch/stage8d.launch.py) · [后台对照实验](tests/compare.py)

| 路线 | 对照 GIF | 误差汇总 | 逐帧对照 | 完整实验记录 |
|---|---|---|---|---|
| 20 s 直线慢走 | [直线 GIF](output/08D_straight_comparison.gif) | [CSV](output/straight_comparison.csv) | [逐帧 CSV](output/straight_frames.csv) | [JSON](output/straight_result.json) |
| 直行、连续左转 90°、沿新方向直行 | [转弯 GIF](output/08D_turn_comparison.gif) | [CSV](output/turn_comparison.csv) | [逐帧 CSV](output/turn_frames.csv) | [JSON](output/turn_result.json) |

两侧录像分别来自对应试验的底盘 RGB 相机与外景相机，按人物起步后的仿真时间配对。绿色为 YOLO 人体框，青圈为估计点投影，粉十字为独立评分点投影，外景金线为实际灯轴。[录像导出](lighting_rgbd_refinement/render.py)

## 同条件复测 · 2026-11-13

下表的原版和优化版均为本轮重跑结果。每一版都取得直线 200/200 帧和转弯 298/298 帧的有效定位。两个试验按起步时间对齐后，人物真实位置的最大差异为直线 0.009 cm 以内、转弯 0.054 cm 以内。[四次运行的对照记录](artifacts/runs/20261113-135039-579715/comparison.json)

| 路线与定位器 | 平均真实间距 | 平均带符号偏差 | 跟随距离 RMS | 三维定位 RMS | 灯轴指向 RMS |
|---|---:|---:|---:|---:|---:|
| 直线 · 8C | 2.262 m | −8.82 cm | 9.08 cm | 11.52 cm | 1.73° |
| 直线 · 8D | 2.352 m | +0.17 cm | 2.04 cm | 1.13 cm | 0.21° |
| 含 90° 左转 · 8C | 2.309 m | −4.13 cm | 5.65 cm | 10.40 cm | 1.82° |
| 含 90° 左转 · 8D | 2.355 m | +0.47 cm | 1.71 cm | 1.33 cm | 0.58° |

直线段中，相机的平均水平测距偏差由 +9.65 cm 降到 +0.58 cm，参考点高度偏差由 −6.25 cm 降到 −0.10 cm。优化版在起步后 0.74 s 出现最大偏差 +9.07 cm，至 2.14 s 后一直保持在设定距离的 ±2 cm 内。优化版灯轴夹角的 95 分位为直线 0.54°、含弯路线 0.98°。

四次实录均通过 20 项集成检查，全部 996 次曝光进入统计；另有 3 项 8D 单元测试和 16 项 8A–8C 回归测试通过。两次直线试验均在采样写入、仿真暂停并收到关闭指令后，出现 Fortress 雷达桥接进程退出异常。两条转弯日志正常，四次试验的所有进程均已退出。逐帧坐标、灯轴方向与 GIF 已独立核验。

## 怎样读结果

底盘中心至人体参考轴的真实水平间距减去 **2.35 m**，得到带符号的跟随偏差。负值表示车过近。跟随距离 RMS 使用每一帧的偏差平方，三维定位 RMS 使用相机估计点到真实躯干点的欧氏距离，灯头指向 RMS 使用实际灯轴与灯面中心至真实躯干点之间的夹角。误差汇总 CSV 另列绝对误差的均值、95 分位与峰值。逐帧 CSV 还保留估计的水平测距偏差与高度偏差。

两版均使用相同的 YOLO 权重、10 Hz RGB-D 相机、跟随距离和速度控制、人物模型、步态及路线。人物以 0.16 m/s 行走，弯道半径 1.00 m。每次验收检查节点订阅、对应文件哈希、整段采样完整性、实际人物轨迹和关节位姿，按两次仿真的独立真值求误差。原始录像与逐帧三维坐标保存在 `artifacts/runs/<运行编号>/<baseline 或 optimized>/<straight 或 turn>/`。
