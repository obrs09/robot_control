# 阶段 8C · 移动人体的定距跟随与照明

人物开始走动后，机器人用底盘云台相机的彩色图与深度图测量其躯干位置，以 **2.35 m** 为目标水平间距自动跟随。底盘相机和灯头从各自的安装位置朝向同一人体参考点。进入本阶段须使用 8C 的独立入口。

## 后台复现实验

在 WSL Ubuntu 22.04 中执行以下命令。默认先做直线，再从同一起始布置另开一次仿真做转弯。脚本只启动 Gazebo 服务器，录制相机话题，并在结束后核验两个独立的 GIF。

```bash
cd /mnt/e/e/7730/final_project/stage_08c_person_follow
bash scripts/test_headless.sh
```

可用 `bash scripts/test_headless.sh --case straight` 或 `--case turn` 单独复现。单独演示可用 `bash scripts/run_sim.sh walk:=straight` 或 `bash scripts/run_sim.sh walk:=turn`。默认无窗口，人物在跟随器连续就绪 1.5 s 后起步。加上 `auto_walk:=false` 可让人物等候，此时在第二个 WSL 终端进入同一目录执行 `source scripts/common.sh`，再通过 `ros2 service call /person_fixture/start_walk std_srvs/srv/Trigger '{}'` 起步。两种启动方式均使用同一人物驱动节点。

也可通过 `/person/stop_follow` 和 `/person/start_follow` 两个 `std_srvs/srv/Trigger` 服务暂停、恢复底盘跟随。暂停底盘时，相机和灯头仍可朝向有效观测。

| 实验 | 人物动作 | 录像与逐帧数据 |
|---|---|---|
| 直线 | 以 0.16 m/s 向前走 20 s，指令路程 3.20 m。 | [GIF](output/08C_straight_follow.gif) · [逐帧 CSV](output/straight_frames.csv) · [完整统计](output/straight_result.json) |
| 转弯 | 先走 1.28 m，以 1.00 m 半径连续左转 90°，再沿新方向走 1.92 m。速度同上。 | [GIF](output/08C_turn_follow.gif) · [逐帧 CSV](output/turn_frames.csv) · [完整统计](output/turn_result.json) |

每次运行的传感器录像、逐帧三维坐标和实测光轴、关节数据及运行日志保存在 `artifacts/runs/<运行编号>/straight` 与 `turn` 下。GIF 中绿框来自 YOLO，青圈来自 RGB-D 定位，粉十字是独立评分使用的真实躯干点。外部相机画面叠加实测的相机与灯头光轴，俯视图绘制人物与机器人的实际轨迹。

## 后台实测 · 2026-11-13

下表对应两个 GIF 的最终复测。误差栏中前者为均方根（RMS），后者为 95 分位。498 次曝光均有匹配的人体框和有效深度定位。[直线原始逐帧记录](artifacts/runs/20261113-133801-a34fd5/straight/frames.jsonl) · [转弯原始逐帧记录](artifacts/runs/20261113-133801-a34fd5/turn/frames.jsonl)

| 路线 | 有效定位 / 曝光 | 实际平均间距 | 距离误差（cm） | 三维定位误差（cm） | 灯轴误差（°） | 相机轴误差（°） |
|---|---:|---:|---:|---:|---:|---:|
| 直线全程 | 200 / 200 | 2.261 m | 9.11 / 9.68 | 11.50 / 11.64 | 1.73 / 1.77 | 2.14 / 2.19 |
| 含左转的整条路线 | 298 / 298 | 2.309 m | 5.63 / 9.59 | 10.41 / 11.57 | 1.83 / 2.17 | 2.12 / 2.39 |

直线段两帧端点之间，人物实走 3.18 m，底盘行驶 3.23 m。相机估计的水平间距平均比真实间距大 9.66 cm，底盘因而跟得偏近，实际平均间距比设定值小 8.86 cm。

转弯实验中，人物走过 4.75 m，方向改变 89.85°。底盘按当前人体位置持续跟随，行驶 3.64 m，车头转过 57.69°，实际人车间距从 2.253 m 至 2.363 m。单取连续转弯的 98 帧，距离误差 RMS 为 6.00 cm，定位误差 RMS 为 10.21 cm，灯轴误差 RMS 为 1.84°。全程灯轴误差峰值为 2.30°。

最终直线实验用默认自动起步入口，转弯实验用手动起步服务。每个场景通过 18 项后台检查，两次仿真进程均正常退出。另有 6 项 8C 测试和 10 项 8A、8B 回归测试通过。

## 模块和信号

| 模块 | 职责 |
|---|---|
| [世界与人物关节](lighting_person_follow/world.py) · [行走模型](lighting_person_follow/gait_mesh.py) · [人物驱动](lighting_person_follow/fixture.py) · [测试路线](lighting_person_follow/walk.py) | 用 8A 的人物纹理和网格，按原模型的髋关节位置生成两个可摆动的腿部。人物单独接收水平移动、转身及左右交替摆腿的命令。 |
| [8B 的深度定位](../stage_08b_person_rgbd/lighting_person_rgbd/localizer.py) | 底盘云台以 10 Hz 采集配准的彩色和深度图。YOLO 人体框与同次曝光的深度、内参及位姿生成地图坐标下的躯干估计点。照明目标沿用站立高度的 60%。 |
| [人体运动估计和底盘控制](lighting_person_follow/control.py) · [ROS 节点](lighting_person_follow/follower.py) | 用最近最多 9 次位置观测估计人的地面速度，将最近 3 次观测补偿到同一时刻后求中位数。根据人车间距偏差、人的径向速度和方位角计算底盘线速度与角速度，保留已有雷达和急停保护。两套云台分别使用实时预测的三维位置。 |
| [无窗口启动](launch/stage8c.launch.py) · [参数](config/follow.yaml) | 复用 8B 的 RGB-D 传感器、7C 的两套云台和 7B 的房间定位。失去有效位置观测达 0.50 s，底盘输出零速度。重新获得稳定观测后可继续跟随。 |
| [独立观测器](tests/observer_follow.py) · [实验验收](tests/run_trials.py) · [GIF 导出](lighting_person_follow/render.py) | 按曝光时刻插值人物、轮式底盘和云台实际位姿，记录三种误差，同时检查人物的行程、左右腿确实摆动、转弯角度及车辆运动。 |

## 误差定义

- **跟随距离误差（cm）** 取人物转轴与底盘中心的真实水平间距，减去 2.35 m。逐帧 CSV 保留有符号偏差，正值表示相距过远，负值表示过近。误差汇总的均值、95 分位和峰值按绝对值计算。
- **人体定位误差（cm）** 为单帧 RGB-D 三维估计点到人物实际躯干参考点的欧氏距离，含垂直方向误差。参考点随人移动、转身，该模型上的离地高度约 1.16 m。
- **灯头指向误差（°）** 为实际灯轴与灯面中心至真实躯干参考点的夹角。另行记录底盘相机光轴误差。统计从人物开始走动持续到该路线结束，包含起步和整个弯道。

实验使用一个人物和简化的交替摆腿步态，以现有仿真底盘能够持续跟上的速度慢行。所得结果适用于此次室内单人仿真。[原人物模型、制作者及许可证](../stage_08a_person_detection/README.md) · [随附素材许可](../stage_08a_person_detection/assets/gazebo/LICENSE)
