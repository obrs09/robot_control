# 阶段 8E · 换人后的 2.35 m 跟随

本阶段评估同一套 RGB-D 标定在新体型和衣着上的表现。用原人物作对照，另设矮瘦、宽厚和高瘦三种人物。每人分别完成 20 秒直线和约 29.82 秒的直行、连续左转 90°、出弯直行。人物速度均为 0.16 m/s，弯道半径为 1 m。底盘跟随设定均为 2.35 m。

## 人物与评分

三种新人物在原 MakeHuman 骨架上改变了身高、横向宽度、躯干厚度与腰型。上衣和长裤使用各自的纹理，宽厚人物的上衣向外加厚、衣摆降低，高瘦人物的上衣加长并带条纹。两腿绕各自变形后的髋关节运动。每个人物的躯干真值取自自身模型从脚底到头顶 60% 高度处的身体中轴，沿用 8D 的参考点定义。用于比较的尺寸按站立网格的实际外包范围计算。[人物配置](config/people.json) · [网格与衣料生成](lighting_person_variation/people.py) · [四人相机实录截图](artifacts/runs/20261113-141018-5fbc36/recorded_participants.jpg) · [8A 原始模型署名](../stage_08a_person_detection/assets/gazebo/person_standing/model.config) · [模型许可证](../stage_08a_person_detection/assets/gazebo/LICENSE)

运行时直接调用 8D 的定位节点和原标定文件。所有试验在开始和结束时核对标定文件、定位算法、YOLO 权重、RGB-D 相机配置、路线及跟随控制的文件指纹。新人物的网格与真值只用于仿真和评分。行走开始时间由实验程序统一控制，即使某个外观导致定位被拒绝，人物也会继续走完整段路线。[8E 启动入口](launch/stage8e.launch.py) · [8D 原标定](../stage_08d_rgbd_refinement/config/torso_profiles.json) · [实验程序](tests/run_matrix.py)

带符号间距偏差为实际水平间距减去 2.35 m，负值表示车偏近。跟随误差与灯头角误差统计整段路线的全部曝光，包括起步和可能的漏检。人体定位误差统计有有效 RGB-D 定位的曝光，同时报告有效帧数。±5 cm 占比表示实际间距落在 2.30–2.40 m 的帧数比例，用于区分长期偏差与短时波动。[指标实现](lighting_person_variation/scoring.py) · [坐标复核与导出](lighting_person_variation/publish.py)

## 2026-11-13 后台实验结果

同一套 8D 标定在八场实验中均成功定位人体。以整段平均真实间距衡量，矮瘦与高瘦人物的两条路线都在设定值的 1.8 cm 以内。宽厚、穿加厚上衣的人物在直线平均偏远 4.97 cm，在含弯路线平均偏远 7.53 cm。下表包含起步段，三个误差列均为均方根误差。

| 人物 / 网格身高 | 路线 | 平均真实间距 (m) | 平均偏差 (cm) | 间距 RMS (cm) | 三维定位 RMS (cm) | 灯轴 RMS (°) | 位于 ±5 cm 的帧 |
|---|---|---:|---:|---:|---:|---:|---:|
| 原标定人物 / 1.92 m | 直线 | 2.353 | +0.27 | 2.33 | 1.23 | 0.22 | 93.0% |
| 原标定人物 / 1.92 m | 转弯 | 2.356 | +0.60 | 2.08 | 1.33 | 0.57 | 95.3% |
| 矮瘦 / 1.61 m | 直线 | 2.332 | −1.80 | 2.98 | 3.01 | 0.14 | 95.0% |
| 矮瘦 / 1.61 m | 转弯 | 2.333 | −1.69 | 2.94 | 2.56 | 0.53 | 88.6% |
| 宽厚 / 1.77 m | 直线 | 2.400 | +4.97 | 5.36 | 4.29 | 0.17 | 85.0% |
| 宽厚 / 1.77 m | 转弯 | 2.425 | +7.53 | 8.04 | 8.31 | 0.27 | 31.5% |
| 高瘦 / 2.03 m | 直线 | 2.367 | +1.72 | 5.33 | 0.80 | 0.69 | 86.0% |
| 高瘦 / 2.03 m | 转弯 | 2.350 | −0.03 | 2.18 | 1.55 | 0.85 | 95.3% |

宽厚人物在含弯路线中的平均 RGB-D 水平测距偏差为 −7.35 cm，实际底盘因此跟得偏远。出弯后的直行段平均偏远 9.71 cm。高瘦人物的直线试验中，起步后前四帧的底盘控制器尚在等待跟踪就绪，约 0.68 s 时偏远达 19.85 cm，该瞬态计入全程 RMS。每种组合各运行一次。三种新人物共用原骨架，且体型与衣着一同改变，本次观测反映的是这些组合在仿真中的表现。

每人直线记录 200 帧、转弯记录 298 帧。全部 1,992 帧均检出人物且得到有效三维位置。各人物的实际路线与同场景对照按时间对齐后，最大位置差为 0.042 cm。8 次仿真均通过 14 项检查，另有 3 项本阶段单元测试和 19 项前阶段回归测试通过。原人物的转弯场和宽厚人物的直线场在录像和数据写完、仿真暂停并发出关闭指令后，各有一个 Gazebo–ROS 消息桥在退出时报错。八次实验的进程均已退出，统计和 GIF 均从完整记录复核。

## 录像与数据

每段录像包含底盘相机原始彩色图和同步外景实录。绿框为 YOLO 人体，青圈为 RGB-D 估计，粉十字为仿真真值，外景金线为实际灯轴。录像按人物起步时间对齐并以约两倍速度播放。[直线四人对照](output/08E_straight_all.gif) · [90° 左转四人对照](output/08E_turn_all.gif)

| 人物 | 直线录像 | 90° 左转录像 |
|---|---|---|
| 原标定人物 | [直线](output/08E_reference_straight.gif) | [转弯](output/08E_reference_turn.gif) |
| 矮瘦，青绿合身上衣、卡其裤 | [直线](output/08E_compact_straight.gif) | [转弯](output/08E_compact_turn.gif) |
| 宽厚，橙色加厚上衣、深色裤 | [直线](output/08E_broad_straight.gif) | [转弯](output/08E_broad_turn.gif) |
| 高瘦，蓝色条纹长上衣、灰裤 | [直线](output/08E_tall_straight.gif) | [转弯](output/08E_tall_turn.gif) |

汇总按人物和路线组织。详细统计另列平均绝对误差、均方根误差、95 分位及峰值。原始相机录像、逐帧三维坐标和仿真日志保存在本阶段的 `artifacts/runs/<运行编号>/<人物>/<路线>/`。[八场汇总 CSV](output/comparison.csv) · [详细误差 CSV](output/error_statistics.csv) · [逐帧 CSV](output/frames.csv) · [运行编号与文件指纹](output/comparison.json)

## 后台复现

在 WSL Ubuntu 22.04 中运行以下命令即可依次完成八场 Gazebo Fortress 仿真，并导出对照录像。

```bash
cd /mnt/e/e/7730/final_project/stage_08e_person_variation
bash scripts/test_headless.sh
```

可用 `--person compact|broad|tall|reference` 和 `--case straight|turn` 单独复测，选定试验的导出文件在该次运行目录的 `exports/`。可用 `--resume <运行编号>` 继续中断的实验。已有全部原始录像时，可用 `source scripts/common.sh` 后执行 `/usr/bin/python3 -s scripts/replay.py artifacts/runs/<运行编号>` 重新导出。运行 `/usr/bin/python3 -s -m unittest discover -s tests` 可检查人物网格与评分坐标、纹理和漏检统计。
