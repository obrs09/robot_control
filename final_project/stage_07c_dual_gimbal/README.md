# 阶段 7C · 底盘相机与灯头独立跟踪

备选配置在底盘左前侧安装双轴相机云台。底盘相机负责识别单面 AprilTag，灯头云台独立指向同一个三维坐标。灯头相机同步记录画面，用于核对照明效果。默认入口使用原来的 6C 灯头相机系统。

## 在 WSL 中运行

```bash
cd /mnt/e/e/7730/final_project/stage_07c_dual_gimbal

# 原 6C 灯头相机模式
bash scripts/run_sim.sh

# 选择 7C 时，在单独的一次启动中运行这一行
bash scripts/run_sim.sh camera_mode:=dual_gimbal
```

等两个云台在标签正面对准后，在第二个终端进入同一目录并执行 `bash scripts/orbit.sh start`。用 `bash scripts/orbit.sh stop` 可中止本圈。两个模式默认都关闭 Gazebo 和 RViz 的图形窗口。共享模型首次安装或更新时，在项目根目录执行 `bash stage_02_robot_control/scripts/build.sh`。

可在原地或绕行中单独改变灯杆高度。进入 7C 目录，用同一 ROS 域向灯杆请求升至 30 cm。

```bash
source scripts/common.sh
ros2 service call /mast/move_lift lighting_aim_interfaces/srv/MoveLift "{lift_m: 0.30, duration_sec: 3.5}"
```

## 两个云台如何配合

1. **正面定位。** 底盘相机读取 ID 0。按每幅图像的曝光时间和相机关节位置，将观测变换到 7B 的房间坐标系。连续五帧稳定识别后锁定静止目标。
2. **独立指向。** 两个云台接收同一位置。相机从底盘上的转轴交点计算方向，灯头从随灯杆升降的转轴计算方向。每套机构拥有单独的关节反馈和轨迹控制器。相机装在底盘上，灯杆升降时只需要灯头补偿高度变化。
3. **整圈与记忆。** 沿用 7B 半径 2 m 的圆周、已知墙面与雷达/里程计定位。可用的五帧视觉估计与已记住的位置相差不超过 12 cm 时，两套云台使用该视觉估计。标签边缘、背面或观测不一致时，两者改用 7B 的目标记忆和当前底盘位姿。圆心在绕行期间固定。原地升降时也可以用最后一次稳定观测维持指向，前提是相机仍在出图且房间定位有效。
4. **正面校正。** 完成一圈并转回正面后清空观测缓存，采集五张新的标签图像。在 7B 的一致性与距离检查通过后更新坐标。两个云台均稳定指向才结束任务。灯头相机、场景相机及仿真真值只参与记录与验收。

该实验使用固定目标和已知的空旷环形通道。背面阶段照向目标最近锁定的位置。如果目标在此期间移动，重新确认它的新位置需要新的观测。

## 代码与复测

| 模块 | 用途 |
|---|---|
| [物理模型](description/camera_gimbal.xacro) · [关节与安装参数](config/camera_gimbal.yaml) · [关节控制器](config/controllers.yaml) | 底盘左前方的安装支架、水平和俯仰两轴、随动的实体相机 |
| [启动与模式选择](launch/stage7c.launch.py) | 组合相机、雷达、灯头和 7B 的自主绕行 |
| [跟踪与记忆](lighting_dual_gimbal/coordinator.py) | 确定两套云台共用的目标，检查相机可用性与结束条件 |
| [相机指向](lighting_dual_gimbal/camera_servo.py) · [连续轨迹](lighting_dual_gimbal/trajectory.py) | 按独立安装位置计算相机角度，补偿底盘运动，发送有速率限制的两轴轨迹 |
| [后台实测](tests/acceptance.py) · [指标核对](tests/assessment.py) · [GIF](lighting_dual_gimbal/render.py) | 同步记录两个相机、真实关节及车身位姿，逐帧计算两条光轴与目标的夹角 |

```bash
bash scripts/test_headless.sh --case default
bash scripts/test_headless.sh --case stationary_blind
bash scripts/test_headless.sh --case lap
```

`stationary_blind` 在底盘静止时把标签原地转到背面，执行一次升降，再转回正面。`lap` 连续执行原地升降、整圈绕行、背面行驶中升降及回程校正。每次记录位于 `artifacts/runs/` 下。整圈记录包含结果 JSON、同步观测与三路视频。通过验收后，导出[本阶段 GIF](output/07C_dual_gimbal_orbit.gif)。青线和金线根据实测相机光轴与灯轴投影到 Gazebo 实录中。画面右侧显示实际控制所使用的定位来源。

## 后台实测 · 2026-11-13

两轮完整仿真各通过 40 项检查。下表为 GIF 对应的最终一轮。误差是实测光轴与指向标签中心的理想方向之间的夹角。测试只从观测端读取 Gazebo 真值，两路相机图像以相同的曝光时间配对。[本轮完整记录](artifacts/runs/20261113-121609-lap-71e76/result.json) · [前一轮完整记录](artifacts/runs/20261113-121039-lap-19361/result.json)

| 场景 | 实测结果 |
|---|---|
| 原地升降 | 灯杆行程 30.00 cm。灯头俯仰变化 6.66°，底盘相机俯仰只变化 0.003°。 |
| 整圈 | 实测绕行 359.97°，圆弧出口距入口 3.29 cm。行驶半径为 2.00–2.03 m。 |
| 整个自动任务 | 931 个同步测量点。相机与灯头角误差的第 95 百分位分别为 0.69° 和 0.37°，峰值分别为 1.17° 和 1.16°。 |
| 标签背面 | 背面测量段连续 25.5 s，256 帧均使用记忆位置。边运动边升降的实测行程为 24.50 cm，期间相机和灯头峰值误差为 0.17° 和 0.31°。 |
| 正面重识别 | 停车转向后采集 5 张新图像，更新后的目标坐标移动 0.54 cm。 |

另行启动默认灯头相机模式，验证了实际识别及灯头跟踪。原地失去标签时的独立测试覆盖了 83 个双相机采样，升降约 30 cm 后重新识别成功。[默认模式记录](artifacts/runs/20261113-120925-default-c14ad/result.json) · [原地使用记忆位置的测试](artifacts/runs/20261113-121353-stationary_blind-b21cb/result.json)
