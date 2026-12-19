# 移动照明机器人：分阶段开发

实机使用树莓派 4B 驾驶台，电脑和手机共享同一个网页。[实机启动和使用说明](hardware/console/README.md)

下表列出仿真阶段及各自入口。仿真环境为 WSL 2 / Ubuntu 22.04 / ROS 2 Humble / Gazebo Fortress。

| 阶段 | 代码位置 | 内容 | 状态 |
|---|---|---|---|
| 1：环境搭建 | `environment_setup/` | ROS 通信、Gazebo、RViz、相机桥接与显卡检查 | 已通过，2026-11-05 |
| 2：机器人模型与手动控制 | `stage_02_robot_control/` | 差速底盘、升降杆、云台、键盘控制、软件停止保护 | 47 项自动检查通过，2026-11-05 |
| 3：相机与目标定位 | `stage_03_target_tracking/` | 相机内参、AprilTag 检测、底盘相对位姿、丢失与恢复 | 6 项单元测试、60 项集成检查及阶段二回归通过 |
| 4：灯头自动指向 | `stage_04_orbit_and_aim/` | 原地瞄准、键盘驾驶及升降时跟踪、手动/自动切换 | 29 项单元测试，112 项后台和 112 项带窗口仿真检查通过 |
| 4B：自主圆弧绕行 | `stage_04_orbit_and_aim/` 内独立 orbit 包 | 单标签正面有限角度绕行、持续指向、键盘接管与超时停止 | 14 项单元测试，93 项后台和 93 项带窗口检查通过，2026-11-06 |
| 5A：雷达与障碍停车 | `stage_05_navigation/` | 360° 模拟雷达、沿运动曲线减速停车、锁定与复位，灯头持续跟踪 | 17 项单元测试，82 项后台和 82 项带窗口检查通过，2026-11-06 |
| 5B：Nav2 绕障 | `stage_05b_nav2/` | 标签相对定位、正面区域约束、Nav2 规划与重规划、灯头持续瞄准 | 11 项单元测试，97 项后台和 97 项带窗口检查通过，2026-11-06 |
| 6A：后台实验评估 | `stage_06_evaluation/` | 无窗口批量实验、独立真值采样、CPU/内存记录、CSV/HTML/PNG 报告 | 14 项单元测试、16 项后台管理检查、36 次重复实验及 186 项数据核查通过，2026-11-06 |
| 6B：照明点与光束显示 | `stage_06b_illumination/` | 标签平面偏移点、实际光轴与光斑、误差显示、无窗口启动和验收 | 35 项单元测试、96 项后台集成检查通过，2026-11-06 |
| 6C：动态跟踪精度优化 | `stage_06c_tracking_optimization/` | 实测速度预测补偿、缩短轨迹窗口、移动及升降精度对照 | 45 项单元测试、9 次后台试验及 373 项集成检查通过，2026-11-06 |
| 6D：最终演示与报告 | `stage_06d_final_presentation/` | 中文演示流程、可追溯实验汇总、英文 LaTeX/PDF 报告与图表 | 3 个新后台复演章节、123 项检查通过；报告已编译并离线检查，2026-11-06 |
| 7A 底盘相机定位与灯头跟踪 | [stage_07a_base_camera](stage_07a_base_camera/README.md) | 固定底盘相机驱动云台，灯头相机独立验证，提供双相机 GIF | 两轮后台仿真各通过 32 项检查，2026-11-13 |
| 7B 单面标签整圈绕行（备选） | [stage_07b_memory_orbit](stage_07b_memory_orbit/README.md) | 底盘相机记忆目标、房间地图定位、360° 持续照明与正面校正。默认沿用灯头相机 | 已通过两轮后台整圈和定位中断停车测试，2026-11-13 |
| 7C 底盘双轴相机云台（备选） | [stage_07c_dual_gimbal](stage_07c_dual_gimbal/README.md) | 相机与灯头分别指向同一单面标签，绕到背面使用 7B 记忆，回到正面校正 | 默认灯头配置、原地升降、失去标签后的升降及 360° 绕行已通过后台仿真。[GIF](stage_07c_dual_gimbal/output/07C_dual_gimbal_orbit.gif) |
| 8A 单人多视角检测 | [stage_08a_person_detection](stage_08a_person_detection/README.md) | 7C 底盘云台相机与 YOLOX-Nano，人原地转身和车辆绕人两项 360° 实验 | 后台逐帧统计正面、侧面和背面检出率与连续漏检时间。[GIF](stage_08a_person_detection/output/08A_person_detection.gif) · [CSV](stage_08a_person_detection/output/detection_rates.csv) |
| 8B 人体三维定位与照明 | [stage_08b_person_rgbd](stage_08b_person_rgbd/README.md) | 底盘云台 RGB-D 相机与 YOLO 人体框定位躯干，两套云台跟踪同一观测点，车按实测圆心绕行 | 后台测量人体转身与车辆绕行期间的三维定位误差和灯轴夹角。[GIF](stage_08b_person_rgbd/output/08B_person_rgbd.gif) · [CSV](stage_08b_person_rgbd/output/tracking_errors.csv) |
| 8C 移动人体跟随与照明 | [stage_08c_person_follow](stage_08c_person_follow/README.md) | 底盘根据 RGB-D 人体位置调速、转向并保持间距，两套云台跟踪行走者 | 独立记录跟随距离、人体定位及灯轴误差。[直线 GIF](stage_08c_person_follow/output/08C_straight_follow.gif) · [转弯 GIF](stage_08c_person_follow/output/08C_turn_follow.gif) |
| 8D 跟随测距偏差校正 | [stage_08d_rgbd_refinement](stage_08d_rgbd_refinement/README.md) | 从多高度深度轮廓校正躯干参考点；两版使用相同的 2.35 m 跟随设定与行走路线 | 跟随距离、人体定位与灯轴误差的后台前后对照。[直线 GIF](stage_08d_rgbd_refinement/output/08D_straight_comparison.gif) · [转弯 GIF](stage_08d_rgbd_refinement/output/08D_turn_comparison.gif) |
| 8E 跨人物跟随 | [stage_08e_person_variation](stage_08e_person_variation/README.md) | 冻结 8D 标定，对原人物及三种新体型与衣着复测 2.35 m 跟随 | [直线四人对照](stage_08e_person_variation/output/08E_straight_all.gif) · [转弯四人对照](stage_08e_person_variation/output/08E_turn_all.gif) · [误差汇总](stage_08e_person_variation/output/comparison.csv) |

从 [阶段二使用说明](stage_02_robot_control/README.md) 开始运行机器人。
目标定位功能与新启动入口见 [阶段三使用说明](stage_03_target_tracking/README.md)。
灯头与键盘功能见 [阶段四使用说明](stage_04_orbit_and_aim/README.md)：自动模式下只调整 lift 时，pan/tilt 会持续补偿。
基础自主运动见 [圆弧绕行使用说明](stage_04_orbit_and_aim/ORBIT.md)：使用 `bash scripts/run_orbit_sim.sh` 启动，再通过 `orbit.sh start` 指定半径、速度、方向与角度。阶段 4B 保留单面标签，只在正面绕行一段圆弧，到终点停车。
雷达减速停车见 [阶段 5A 使用说明](stage_05_navigation/README.md)。阶段 5A 靠近障碍时停车，移开障碍后须复位并发起新请求。
**Nav2 基础入口见 [阶段 5B 使用说明](stage_05b_nav2/README.md)**：从该目录运行 `bash scripts/run_sim.sh`，再发起有限角度绕行。Nav2 会在标签正面允许区域内绕过障碍，灯头持续瞄准；若允许区域完全堵住则停车。该阶段仍不做完整 360° 绕行。
**不占用屏幕的批量实验入口是 [阶段 6A 使用说明](stage_06_evaluation/README.md)**：在该目录执行 `bash scripts/start.sh`，默认 12 个场景各重复 3 次；`status.sh` 查看进度，`stop.sh` 停止。每次单独启动无窗口仿真，结束后自动清理，并保存可手动打开的离线报告。
**照明基础功能入口是 [阶段 6B 使用说明](stage_06b_illumination/README.md)**：在该目录执行 `bash scripts/start.sh` 后台启动，`point.sh --right 0.15 --up 0.10` 设置标签右侧 15 cm、上方 10 cm 的照明点。灯头指向指定点，底盘仍围绕原始标签中心规划。默认不打开窗口；RViz 配置包含光束、光斑、落点误差图层。
**最新优化入口是 [阶段 6C 使用说明](stage_06c_tracking_optimization/README.md)**：在该目录执行 `bash scripts/start.sh`，保持上述照明点、导航与显示功能，并补偿移动和升降时的执行滞后。两轮同条件仿真中，移动与升降的落点 RMS 从 11.05 cm 降至 1.45 cm，原地升降从 2.62 cm 降至 0.40 cm；默认后台运行，无窗口。
**最终演示与报告见 [阶段 6D](stage_06d_final_presentation/README.md)**：提供 10 页英文报告、可独立编译的 LaTeX 源码 ZIP、中文讲稿和实验 CSV/JSON。在该目录执行 `bash scripts/rehearse.sh` 可后台复演原地升降、移动绕障升降和失效保护；不会弹出查看器。
本机 WSL 下的启动脚本会将 Gazebo 和 RViz 放在一个兼容显示窗口中，解决两个独立窗口同时运行时的鼠标无响应问题；启动命令仍是 `bash scripts/run_sim.sh`。
Gazebo 查看器使用 Ogre 2 软件渲染；阶段二至四的相机服务保留 NVIDIA 渲染。
阶段 5A 为解决本机 NVIDIA / WSL 雷达固定输出 0.1 m 的问题，使用 Ogre 1 软件传感器渲染。阶段 5B 改用 Ogre 2 软件传感器渲染，解决本机 Ogre 1 长时间运行时偶发的渲染线程卡住问题；两个阶段可独立运行。
阶段一保留原目录名，启动脚本和已有测试记录仍可单独使用。

阶段二按职责拆成四个 ROS 包：`lighting_description`（模型）、`lighting_sim`（仿真）、`lighting_control`（控制）、`lighting_bringup`（组合启动）。每个阶段拥有自己的启动入口、配置、测试与说明。

阶段六 A 已实现后台实验与评估，6B 已实现照明点和几何光束显示，6C 已完成移动和升降跟踪优化，6D 已整理最终演示与报告。新阶段通过 ROS 接口复用前面的模型与控制包。实机识别复用阶段 8A 的 YOLOX 模型和检测器，相机采集与云台跟随使用 `hardware/camera_live/`。

`latex_proposal/` 和 Word 文件属于提案文档；`proposal_work/` 属于文档制作过程，不是机器人运行代码。
