# 阶段 5B：Nav2 绕障与 AprilTag 持续瞄准

本阶段把阶段 4B 的有限角度绕行接入 Nav2，并保留阶段 5A 的激光减速、停车和锁定保护。底盘允许偏离名义圆弧，向外绕过障碍，再返回指定半径和终点。灯头由独立的阶段四模块持续瞄准标签，lift 改变时也会补偿。

单面 AprilTag 仍须可见。这里的“绕行”是一段标签正面的有限圆弧；障碍把允许区域完全堵住时，机器人会停车并结束当前请求。

## 运行

在 **WSL 的 Ubuntu** 终端中运行。先关闭其他阶段的仿真，避免相同 ROS 话题冲突。

```bash
cd /mnt/e/e/7730/final_project/stage_05b_nav2
bash scripts/run_sim.sh
```

等相机看到标签、灯头对准，Nav2 的三个服务完成启动后，在另一个 Ubuntu 终端中运行：

```bash
cd /mnt/e/e/7730/final_project/stage_05b_nav2
bash scripts/orbit.sh start --radius 2 --speed 0.15 --angle 60 --direction ccw
```

默认场景的标签在 `(3, -1.4, 1.25)`，橙色方块挡在名义圆弧上。机器人先接近 2 米半径，再完成约 60° 逆时针圆弧。避障时距离会增大；接近灯头 pan 限位时，机器人先停下，通过 Nav2 原地朝向标签，再继续行驶。看到短暂倒车或原地转向是正常的。

到达终点后底盘保持停止，灯头继续瞄准。重新运行同方向 60° 可能越出标签正面而被拒绝。返程可先移开方块，再明确发起顺时针请求：

```bash
bash scripts/obstacle.sh clear
bash scripts/orbit.sh start --radius 2 --speed 0.15 --angle 60 --direction cw
```

常用操作：

| 操作 | 命令 |
|---|---|
| 查看绕行状态 | `bash scripts/orbit.sh status` |
| 停止本次导航，继续瞄准 | `bash scripts/orbit.sh stop` |
| 查看障碍保护 | `bash scripts/navigation.sh status` |
| 障碍清除后复位保护 | `bash scripts/navigation.sh reset` |
| 恢复默认方块 | `bash scripts/obstacle.sh place` |
| 放置/移开封路墙 | `bash scripts/obstacle.sh block` / `unblock` |
| 键盘驾驶 | `bash scripts/run_keyboard.sh` |
| 自动瞄准时升降 | `bash scripts/move_lift.sh --lift 0.20 --duration 3` |
| 开关自动瞄准 | `bash scripts/set_aim.sh on` / `off` |

键盘 W/S/A/D 可接管导航；空格取消导航并停车；X 停止底盘和关节；C 复位软件急停。复位后需重新启用瞄准、明确发起新的导航请求。移开障碍或恢复传感器不会自动恢复旧任务。`obstacle.sh` 只调整仿真场景，定位和避障代码不读取障碍物真实坐标。

## 安装和构建

本机已经安装 ROS 2 Humble 的 Nav2 和 Cyclone DDS。新安装的 Ubuntu 22.04 在完成阶段一至 5A 的环境依赖后执行：

```bash
cd /mnt/e/e/7730/final_project/stage_05b_nav2
bash scripts/install_dependencies.sh
bash scripts/build.sh
```

`build.sh` 会先构建依赖的旧阶段，然后构建本阶段三个包。构建产物保存在 Ubuntu 的 `~/.cache/lighting_robot/stage_05b`，源码仍在 Windows 项目目录。单独调整本阶段时可用 `STAGE5B_SKIP_PREVIOUS_BUILD=1 bash scripts/build.sh`。

本阶段脚本默认使用 `rmw_cyclonedds_cpp`，解决此机器上 Fast DDS 服务应答偶发超时的问题。所有本阶段终端都通过 `scripts/common.sh` 加载相同环境；旧阶段的默认通信设置不变。直接使用 `ros2` 命令前也须 `source scripts/common.sh`。

Gazebo/RViz 延续兼容显示窗口。阶段 5B 的相机、激光服务和 Gazebo 查看器使用 **Ogre 2 软件渲染**，场景关闭太阳阴影以减少渲染开销。阶段二/三增加了可选的 `server_render_engine` 参数，旧阶段默认仍为 Ogre 1。

本机 Mesa 23.2.1 / LLVM 15 的 Ogre 1 长时间相机与雷达测试曾卡在 llvmpipe 渲染线程，进而阻塞整个仿真。本阶段改用 Ogre 2 的传感器路径，没有延长雷达失效停车的超时。诊断调用栈保存在 `artifacts/headless/gazebo_stack.log`。

## 按模块组织

| 模块 | 文件 | 职责 |
|---|---|---|
| 标签定位 | `lighting_tag_localization/localizer.py` | 将图像时刻的标签位姿与里程计组合，发布 `tag_map → odom` 和有效性心跳 |
| 启动顺序 | `lighting_tag_localization/start_nav2.py` | 等待视觉定位就绪后启动 Nav2 服务 |
| 区域策略 | `lighting_nav2_orbit/policy.py` | 构造正面扇环约束，验证路径顶点和线段是否越界 |
| 导航协调 | `lighting_nav2_orbit/coordinator.py` | 调用规划、路径跟随、转向动作，管理有限圆弧、重规划、停止和键盘接管 |
| Nav2 配置 | `lighting_nav2_bringup/config/nav2.yaml` | Navfn A*、Regulated Pure Pursuit、Spin、代价地图与激光输入 |
| 仿真与显示 | `lighting_nav2_bringup/{launch,worlds,rviz}` | 组合旧阶段功能、添加方块/封路墙、显示雷达/路线/代价地图 |
| 验收 | `tests/` | 单元测试、真实 Gazebo/Nav2 验收与操作脚本检查 |

以上包均位于 `ros2_ws/src/`。阶段 2、3、4、5A 的功能通过已有 ROS 接口复用。

```mermaid
flowchart TD
    Camera[相机与 AprilTag 位姿] --> Locate[标签坐标系定位]
    Odom[里程计与 TF] --> Locate
    Camera --> Aim[独立灯头瞄准与升降补偿]
    Aim --> Joints[pan / tilt / lift]
    Locate --> Supervisor[有限圆弧协调器]
    Request[显式角度 / 半径请求] --> Supervisor
    Lidar[模拟雷达 /scan] --> Costmap[Nav2 代价地图]
    Sector[正面扇环约束] --> Costmap
    Costmap --> Planner[Navfn A* 路径规划]
    Supervisor --> Planner
    Planner --> Validate[路径区域验证]
    Validate --> Follow[Nav2 FollowPath / RPP]
    Supervisor --> Spin[Nav2 Spin 朝向标签]
    Follow --> Gate[协调器速度选择与超时门控]
    Spin --> Gate
    Keyboard[键盘接管] --> Gate
    Gate --> Guard[阶段 5A 雷达减速与停车]
    Lidar --> Guard
    Guard --> Final[阶段 2 最终命令保护]
    Final --> Base[底盘控制器]
```

`tag_map` 的原点是标签在地面的投影，+X 是标签正面向外的法线，+Y 为逆时针方向。定位使用真实 AprilTag 检测和图像时间的 TF；仿真真值只供测试计算误差。该任务针对静止标签，采用标签相对定位，没有加入 AMCL、SLAM 或整栋建筑地图。

Nav2 以约 1 Hz 重规划，20 Hz 控制。调用的是实际的 `ComputePathToPose`、`FollowPath` 和 `Spin` 动作服务器，没有额外的手写避障速度来替代 Nav2。阶段四的键盘/任务状态接口被复用；所有 Nav2 速度必须经过阶段 5A 和最终命令保护，不能直接驱动底盘。

## 边界与参数

- 请求范围：半径 1.5–3.5 m、速度 0.04–0.20 m/s、单次角度 5–60°。默认建议使用上面的 2 m / 0.15 m/s / 60° 场景。
- 请求的起点、终点必须位于标签正面 ±40° 内。规划区域最多 ±42°，运行时检查 ±44°；每条路径还限制在本次起止角两侧各 6° 的走廊内。
- 绕障主要向外，名义半径外最多允许约 1.2 m；路径允许少量内侧偏差以容纳栅格和跟踪误差。若在该区域内没有可行路线，约 5 秒后结束请求，保持停止。
- 底盘实际保守包络半径为 0.34 m。全局规划半径 0.64 m、局部碰撞检查半径 0.52 m，为跟踪误差和阶段 5A 停车距离留出空间。这些是仿真配置，需要在真实底盘上重新测量和调参。
- 灯头 pan 接近 ±2.0 rad 时触发朝向标签的转向，早于 ±2.6 rad 机械限位。转向、倒车和避障期间仍由独立瞄准模块闭环控制灯头。
- 标签丢失、雷达/定位失效、导航速度超时、键盘接管或急停都会停止当前任务。Nav2 迟到的结果不会重新启动已取消任务。
- 2D 雷达只能检测扫描平面内的物体；升降杆/灯头上方障碍、复杂人群和真实硬件尚未验证。雷达自遮挡处理沿用 5A 的理想化仿真安装方式。

## 测试与记录

```bash
bash scripts/test.sh
LIGHTING_ACCEPTANCE_GUI=1 bash scripts/test.sh
```

结果分别记录到 `artifacts/headless/` 和 `artifacts/gui/`，含 `results.json`、位置/瞄准采样、Nav2 路径和运行日志。验收直接读取 Gazebo 的底盘真实位置及实际灯头 TF，计算与障碍的间距、正面角度及灯光方向误差；这些数据不会输入导航算法。

在本阶段目录执行 `/usr/bin/python3 -s tools/plot_results.py` 可重画轨迹与误差图。`-s` 使用系统 Python 的库，避免用户目录中 NumPy 2 与 Ubuntu 自带 Matplotlib 的版本冲突。

操作脚本检查：先 `source scripts/common.sh`，再运行 `/usr/bin/python3 tests/cli_acceptance.py`；加 `--keep-demo` 会确认默认 ROS 域没有其他仿真，再留下一个静止的带窗口演示。

2026-11-06，本机最终配置通过 **11 项单元测试、97 项后台验收和 97 项带窗口验收**。覆盖静态绕障、行驶中加入障碍后重规划、无障碍返程、完全封路、键盘接管、Nav2 规划/控制服务中断、定位/雷达中断、升降补偿、急停与恢复。所有取消或故障恢复场景均检查旧任务不会自行重新启动。

默认 2 m / 0.15 m/s / 60° 场景的独立真值测量：

| 指标 | 后台 | 带窗口 |
|---|---:|---:|
| 静态绕障完成角度 | 60.21° | 60.32° |
| 静态绕障过程最大标签正面角度绝对值 | 35.19° | 35.30° |
| 静态绕障最大半径（进入圆弧后） | 2.980 m | 2.979 m |
| 终点实际半径 | 2.081 m | 2.079 m |
| 静态绕障最小底盘包络至障碍间距 | 0.402 m | 0.409 m |
| 动态加障最小间距 | 0.376 m | 0.376 m |
| 静态绕障最大灯头指向误差 | 6.98° | 7.24° |
| 动态加障最大灯头指向误差 | 6.70° | 7.13° |
| 无障碍返程最大灯头指向误差 | 7.84° | 7.68° |

间距按实际底盘中心、0.34 m 保守包络和障碍真实边界计算。灯头误差按实际 `light_frame` 方向计算，包含转向期间的瞬时跟踪延迟。到达静态绕障终点并稳定后，两次灯头误差均小于 0.01°。这是本机这些仿真场景的实测结果，不代表所有布置都能绕过；默认传感器和控制延迟仍会造成运动中的角度误差。

带窗口实测图：

![静态绕障、无障碍返程与动态障碍轨迹](artifacts/gui/trajectories.png)

![实际灯头指向误差与距离](artifacts/gui/tracking.png)

完整检查和原始数值见 [后台结果](artifacts/headless/results.json) 与 [带窗口结果](artifacts/gui/results.json)。

共用启动参数调整后，另行重跑阶段 5A：**17 项单元测试和 82 项后台验收全部通过**，原有雷达减速、停车、锁定、键盘控制与灯头跟踪保持正常。

操作脚本另外通过 **21 项检查**，包括三个 Nav2 服务启动、障碍物移入/移出、状态查询、非法角度拒绝、停止、瞄准开关和结束时底盘静止，见 [脚本检查结果](artifacts/cli/results.json)。

## 参考

- [Nav2 Humble 默认配置](https://github.com/ros-navigation/navigation2/blob/humble/nav2_bringup/params/nav2_params.yaml)：节点、代价地图和插件参数。
- [Regulated Pure Pursuit（Humble）](https://github.com/ros-navigation/navigation2/blob/humble/nav2_regulated_pure_pursuit_controller/README.md)：路径跟随、碰撞检测和倒车；本配置启用倒车，因此关闭 RPP 自带的 rotate-to-heading，转向交给独立 Spin 动作。
- [Nav2 动作定义](https://github.com/ros-navigation/navigation2/tree/humble/nav2_msgs/action)：ComputePathToPose、FollowPath、Spin 的接口。
