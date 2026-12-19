# Robot Control

机器人课程 Lab 1–7 和移动照明机器人项目的源码。各实验独立构建。多处使用相同的 ROS 2 包名，请从对应实验目录进入工作区。

## 课程实验

| 目录 | 任务与入口 |
|---|---|
| [Lab 1](lab/lab1) | 通过 `draw_polygon.py` 生成多边形运动轨迹。 |
| [Lab 2](lab/lab2) | `detection.py` 包含目标提取算法，`detect_image.py` 处理本地图像，`object_detection.py` 接入 ROS。 |
| [Lab 3](lab/lab3) | `dead_reckoning.py` 估计位姿，`plot.py` 分析轨迹。 |
| [Lab 4](lab/lab4/src/my_package) | 碰撞、近障避让与速度仲裁。启动文件和参数分别放在 `launch/` 和 `config/`。 |
| [Lab 5](lab/lab5) | 手眼标定、AprilTag 定位与导航。主程序在 `src/`，`tag_136mm/` 是 136 mm 标签实验，`field/` 是分开使用的现场工具。 |
| [Lab 6](lab/lab6) | 正运动学服务、双目方块定位、抓取与放置。`src/` 包含 ROS 2 包，根目录保留运动学推导和练习。 |
| [Lab 7](lab/lab7) | [移动导航 V4.35](lab/lab7/finals/mobile)、[多站总控](lab/lab7/finals/link)、[示教](lab/lab7/Lab7_Mobile_Teach)、[吸取](lab/lab7/Lab7_Vacuum) 和 [竞赛](lab/lab7/Lab7_Race_v2)。 |

建议在 Ubuntu 22.04 和 ROS 2 Humble 环境中使用。Lab 4–6 可分别在各自含有 `src/` 的目录里运行 `colcon build --symlink-install`。Lab 5 的现场工具有独立的精简包，主工作区构建时会跳过它。Lab 7 的各个任务也有独立依赖，`lab6_final/` 和 `code_update/` 保留了竞赛用的抓取服务和相机启动配置。

**角度单位**　Lab 6 的正运动学服务按弧度计算。Lab 7 的吸取和竞赛程序各自带有按度计算的实现。启动前请确认当前加载的是对应实验的工作区。

## 移动照明机器人

[分阶段开发说明](final_project/README.md) 包含 ROS 2、Gazebo 及各阶段的启动说明。阶段之间会相互导入，请保持目录相对位置。

| 目录 | 内容 |
|---|---|
| [hardware/console](final_project/hardware/console) | 驾驶台、底盘和传感器、定距跟随、手控圆弧、避障、灯光联动、实验记录和测试。 |
| [hardware/camera_live](final_project/hardware/camera_live) | 相机采集、人体和人脸检测、云台控制。检测还会使用 [阶段 8A](final_project/stage_08a_person_detection) 的模型与代码。 |
| [hardware](final_project/hardware) | 机械安装件生成脚本、相机到灯头的几何模型、独立底盘测试工具。 |
| [environment_setup](final_project/environment_setup) 和 `stage_*` | 环境准备、机器人建模、定位、轨迹、照明、人物跟踪和仿真评估。 |
| [outputs](final_project/outputs) | 按实验分组的复算、回放和绘图源码。脚本沿用原实验目录的相对路径，输入数据须另备。 |

## 离线检查

在 Linux 或 WSL 准备好 Python 3、NumPy、OpenCV、PySerial、PyYAML 和 Node.js 后，进入驾驶台目录。以下检查使用模拟设备。

```bash
cd final_project/hardware/console
OPENBLAS_NUM_THREADS=1 python3 -B -m unittest discover
node --test test_web.cjs
```

可选的实拍照片和实验录制只保存在本地。驾驶台相关测试缺少输入时会标明跳过。Lab 7 的历史回放需要对应的 `evidence/`、`recordings/` 和 `reports/`。不会随源码分发个人照片、课程资料、原始视频、设备登录信息或离线系统安装包。第三方模型和接口保留随附的许可信息。

部署前请按实际环境配置主机、账号、网络和串口。Lab 7 总控还需要各机械臂工作站的外部程序。操作硬件的启动脚本与上述离线检查分开使用。
