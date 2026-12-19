# 阶段 8A · 单人多视角 RGB 检测

将轻量 YOLOX-Nano 接到底盘双轴云台相机的彩色画面，测量人体转身和车辆绕行时的逐帧检出率。使用阶段 7C 实际的相机安装位置、关节、控制器和图像参数。两项实验依次使用同一个带纹理的三维人物模型、同一个房间和同一组检测参数。

## 运行与输出

在 WSL Ubuntu 22.04 中执行以下命令。

```bash
cd /mnt/e/e/7730/final_project/stage_08a_person_detection
bash scripts/test_headless.sh
```

脚本使用独立仿真通信域和随机 Gazebo 分区，无窗口运行，结束时清理本次启动的进程。模型与权重已保存在本阶段。若需恢复缺少的文件，可运行 `python3 scripts/prepare_assets.py`。独立启动仿真可用 `bash scripts/run_sim.sh`。

结果包括[双场景 GIF](output/08A_person_detection.gif)、[检出率 CSV](output/detection_rates.csv) 和[本次实验汇总](output/experiment.json)。每次运行的原始 RGB 录像、场景录像、逐帧 JSONL（所有候选框、参考框、曝光时间、视角、置信度等）及运行日志位于 `artifacts/runs/` 下。

## 实验设置

| 项目 | 做法 |
|---|---|
| 人原地转身 | 底盘停车，人物的竖直关节以 0.25 rad/s 旋转。根据人物实际位姿确认转满一圈，然后停止。 |
| 车绕站立的人 | 人物朝向固定，车在房间中自主驶入半径 2.35 m 的圆周、转向切线并绕一圈。依据实际车身位置确认闭合。只统计圆周段。 |
| 取景与运动 | 房间内预先标出站位，沿用 7B 的雷达与里程计定位、7C 云台和速度保护。相机从自己的高度朝站位上方 0.95 m 处取景。固定的圆心使漏检不会提前终止某个视角的采样。 |
| 检测 | 输入为底盘相机 640 × 480、10 Hz 的 RGB 画面，按官方预处理缩放并填充到 416 × 416。在 CPU 上运行 YOLOX-Nano 的 COCO 权重，取 `person` 类，分数阈值 0.30，非极大值抑制阈值 0.45。 |
| 对照 | 真值观测端在每张图像的曝光时刻插值车身、人物位姿和云台角度，把人物网格凸包投影成二维参考框。模型检测节点只订阅 RGB 和系统时钟。 |

正面定义为相机相对于人物身体正前方的水平夹角绝对值小于 45°。侧面为 45° 至小于 135°，左右侧合计。背面为 135° 至 180°。相机装在车头偏左处，角度采用相机的实际位置计算。

每一帧都进入统计。有置信度达标的人体框，且与参考框的交并比（IoU）至少为 0.50，计为检出。空结果和位置不符的框均计为漏检。连续漏检时长按连续漏检帧数除以 10 Hz 计算，可跨视角边界。各视角另行记录最长时长，车辆分别经过左侧和右侧的两段独立计时。任何缺失曝光或缺失推理结果都会触发验收错误。

## 后台实测 · 2026-11-13

两轮相同设置的实验均完成。下表是 GIF 对应的第二轮，分子为与人物成功匹配的帧数，分母为该视角的全部曝光帧数。[本轮逐帧记录](artifacts/runs/20261113-124522-b66b2e/frames.jsonl) · [第一轮记录](artifacts/runs/20261113-124054-f40a52/result.json)

| 实验 | 正面 | 侧面（左右合计） | 背面 | 最长连续漏检 |
|---|---:|---:|---:|---:|
| 人原地转一圈 | 62/62（100%） | 126/126（100%） | 63/63（100%） | 0.0 s |
| 车绕站立的人一圈 | 226/226（100%） | 388/388（100%） | 195/195（100%） | 0.0 s |

人物关节的转动停止指令在实测 360.48° 时触发。10 Hz 相机首末曝光之间覆盖 358.10°。车辆实测绕行 359.90°，圆弧终点距入口 3.15 cm。两段共 1,060 张图像都有对应的推理结果。侧面置信度中位数在两项实验中均约为 0.86，正面与背面约为 0.89–0.90。

本次使用一个衣着固定、无遮挡的三维人物，光照和站位均固定。人体平移、多人交叉、遮挡和实物相机的检出率需要分别测量。复测结束后全部仿真进程已退出；灯杆控制节点在 ROS 关闭时记录了一条异常，已完成的两段采样与录像均已逐帧核验。

## 模块与来源

| 模块 | 内容 |
|---|---|
| [模型推理](lighting_person_detection/detector.py) · [ROS 节点](lighting_person_detection/detection_node.py) | 图像预处理、官方 ONNX 执行、逐帧人体框与置信度。 |
| [测试场景](worlds/participant.sdf) · [运动控制](lighting_person_detection/course.py) · [启动入口](launch/stage8a.launch.py) | 人物在原地转动，真实车轮驱动底盘，7C 相机云台保持取景。 |
| [观测](tests/observer.py) · [统计](lighting_person_detection/measurement.py) · [后台实验](tests/experiment.py) | 曝光时间对齐、独立参考框、正侧背分类、漏检计时和轨迹核验。 |
| [录像导出](lighting_person_detection/render.py) | 在原始拍摄画面上绘制实际检测框，同步显示外部相机、俯视轨迹和统计。 |

权重取自 Megvii 发布的 [YOLOX-Nano ONNX](https://github.com/Megvii-BaseDetection/YOLOX/tree/main/demo/ONNXRuntime)，使用项目随附的 Apache-2.0 许可，固定权重哈希见 [weights.sha256](config/weights.sha256)。素材为 Marina Kollmitz 制作的 MakeHuman 站姿模型，来自 [Open Robotics 的 gazebo_models](https://github.com/osrf/gazebo_models/tree/8163eb4b5e7e21985c6591d1c0bfb56468c0093f/person_standing)，保留[随附许可](assets/gazebo/LICENSE)与作者信息。
