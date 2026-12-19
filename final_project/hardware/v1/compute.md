# 树莓派、双相机与雷达接口

**双云台更新。** 底盘相机随新增的水平、俯仰轴转动。在固定姿态验收时可用机械定位销复现原标定；运动时须读取两轴角度并按图像时间更新相机位姿。[底盘相机的两轴反馈与定位](dual-gimbal.md)

首版选 **Raspberry Pi 4 Model B 4 GB + 两台 Arducam B0332 USB 相机**。Pi 放在底盘下层，散热片四周留通风空间。先让底盘相机在车上完成 AprilTag 定位，再加灯头相机验证指向。两路都走 Linux 的 USB 视频接口（UVC），保留 CSI 插座。下文是设计预算和接入方法，尚无样机电流或帧率实测。

## 主机选型

| 候选 | 对现有 Humble 项目的影响 | 电源与扩展 | 美国裸板价 |
|---|---|---|---|
| **Pi 4B 4 GB** | 原生装 Ubuntu Server 22.04.5 arm64 与 ROS 2 Humble。无桌面运行，RViz 和仿真留在开发机。两路 640 × 480、检测 10 Hz 是待验证目标。 | 四核 Cortex-A72，1 个 CSI 相机接口，2 × USB 3、2 × USB 2。USB-C 输入按 5 V / 3 A，四个 USB-A 外设合计最多 1.2 A。 | **$120**，Adafruit 页面列有货。[厂家规格](https://www.raspberrypi.com/products/raspberry-pi-4-model-b/specifications/) · [美国销售页](https://www.adafruit.com/product/4296) |
| Pi 5 4 GB | 双路视觉与后续 Nav2 有更多计算余量。Canonical 的支持表从 Ubuntu 24.04 开始列 Pi 5，22.04 栏为空。项目坚持 Humble 时可用 24.04 主机加 Jammy/Humble arm64 容器，需另验证 USB 设备映射、网络发现和延迟。 | 四核 Cortex-A76、两个 MIPI 相机/显示接口、四个 USB-A。5 V / 5 A USB-PD 供电时 USB 外设合计 1.6 A，普通 5 V / 3 A 供电时默认合计 0.6 A；额外计散热和供电重量。 | **$130**，Adafruit 页面列有货。[厂家型号对照](https://www.raspberrypi.com/news/raspberry-pi-product-series-explained/) · [美国销售页](https://www.adafruit.com/product/5812) |

如果实测内存成为瓶颈，同页 Pi 4B 8 GB 标价 $190，仍使用相同的 CPU。优化顺序是看两路帧时与 CPU，再看交换和内存；需要时降低验证相机的处理频率，保住底盘控制回路。美国美元网页标价核查于 2026-11-13，税、运费及交付日期另计。Humble 官方一级支持包括 Jammy arm64。[Ubuntu 各机型支持表与 22.04 镜像](https://ubuntu.com/hardware/docs/boards/how-to/ubuntu_supported/raspberry-pi/) · [ROS 2 Humble 发布说明](https://discourse.ros.org/t/ros-2-humble-hawksbill-released/25729) · [树莓派 USB、电源及 GPIO 规格](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html)

## 主机电源与端口

| 从 | 到 | 电气与核对 |
|---|---|---|
| 已确认稳压的上装 12 V 逻辑支路，经支路保险的正极与相应 0 V | **Konnected DC to USB-C PD Converter** 直头型的 DC 输入正、负 | 厂家输入 10–30 V DC。随车时电池与前级稳压/保护须覆盖满电、低电和电机启动电压，正负以模块标识定。厂家额载效率 90%，环境 **超过 35 °C 时额定电流减半**。[厂家规格与美元售价 $20.45](https://konnected.io/products/usb-pd-type-c-dc-fast-charge-power-converter) |
| 转换器原装 USB-C 公头 | Pi 4B 的 USB-C **PWR IN** | 保留原装 Type-C 识别/协商线（CC），仅使用默认 5 V；避免带升压请求的诱骗线。厂家称 5 V 档最高 3.25 A，本版按 3 A 设计。暖箱内若触发上述降额，要更换能在实温下持续输出 5 V / 3 A 的成品。台架也可由官方 5.1 V / 3 A 插墙电源单独供 Pi，一次只选一个输入。 |
| Pi USB-A 口 1，底盘端留应力释放 | 底盘 B0332 的原配 USB 线 | 5 V 电源/地与数据通过成品 USB 线。相机装在底盘云台，随两轴转动，安装高度与桅杆升降独立；机座上固定线夹，两轴各留松弛弯。 |
| Pi USB-A 口 2，底盘端留应力释放 | 灯头 B0332 的原配 USB 线 | 厂家默认 1 m。按实际杆行程选线，在杆底、杆顶和灯头两轴留松弛弯；测全行程与转角组合，确保不会绷紧或卷轴。 |
| Pi USB-A 口 3、4 | 预留给上装控制器及底盘适配器 | 两路相机已占两个口。若底盘使用 Wi-Fi，释放一个口；云台若另用 USB，则占用相应空口。键盘可从开发机 SSH 控制。对需要的端口数和电流分别计数。 |
| 可选的独立 5 V 支路 → 集线器的外部供电 USB-C；集线器上行 USB-A → Pi | 后续雷达或超出端口数的设备 | 例选 Raspberry Pi USB 3 Hub，四个下行口，自供电输入 5 V / 3 A。确认上行不回灌、每口供电能力满足实物，独立计入电源预算。用 USB 测试转接板，在 Pi 未接而集线器外供电时先检查上行 VBUS。[厂家文档](https://www.raspberrypi.com/documentation/accessories/usb.html) · [美国销售页 $15](https://www.adafruit.com/product/6012) |

12 V 输入端预算约为 **5 V × 3 A ÷ (12 V × 0.90) = 1.39 A**。这是按整条 Pi 支路满载预留的数，已含从 Pi 的 USB-A 取电的相机及小外设。厂家标静耗小于 30 mA，实际效率随工况变化，须在最低输入电压和最高箱温再验。若后装集线器有专用降压器，按它承担的负载另算；以 5 V / 3 A 全部用尽估算，可另需约 1.39 A @ 12 V。

Pi 上电前，用能模拟普通 Type-C 受电端的测试板和负载检查默认 5 V、有载压降及 3 A 持续供电能力。装回 Pi 后在主机端复测（例如用绝缘夹测 40 针座物理针 4 的 5 V 对针 6 的地，**仅作电压测量**），覆盖开机、双相机同时启流和上装电机启动。整机验收目标设为 4.75–5.25 V 且无欠压、重启、相机掉线；短时跌落用能捕获瞬态的仪表。Pi 所有 GPIO 信号只用 3.3 V；遇到 5 V TTL 输入输出按方向转换，12 V 传感器和电机线路经适配的驱动或隔离接口。[官方 GPIO 电平和引脚图](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html)

## 两路相机及软件对接

B0332 使用黑白 OV9281 全局快门、低畸变 M12 镜头，厂家列水平视角 70°，与阶段 7A 仿真的约 74.5° 接近。38 × 38 mm 裸板适合固定在薄支架上，装灯时称相机、支架及随动线束的实际总重。每台工作电流上限 **200 mA @ 5 V**，两台合计 **400 mA**，Pi 4 的 1.2 A USB 总额还剩 800 mA 给其他外设；插入瞬态与开流峰值仍需测量。厂家标价 **$49.99/台**，美国 RobotShop 页面列 $63.12、待补货。[厂家商品页](https://www.arducam.com/blog/product/arducam-100fps-global-shutter-usb-camera-board-1mp-720p-ov9281-uvc-webcam-module-with-low-distortion-m12-lens-without-microphones-for-computer-laptop-android-device-and-raspberry-pi/) · [厂家数据表第 3 节](https://cdn.robotshop.com/media/A/Adu/RB-Adu-256/pdf/arducam-1mp-ov9281-usb-camera-120fps-global-shutter-uvc-low-distortion-m12-lens-datasheet.pdf) · [美国销售页](https://www.robotshop.com/products/arducam-120fps-global-shutter-usb-camera-board-1mp-ov9281-uvc-m12-lens)

1. 把两台相机固定后，按 USB 物理路径或唯一序号绑定为底盘/灯头两路，重启后遮挡各一台核对身份。先查两台设备共同支持的格式和帧率，优先试 MJPEG 640 × 480。若相机只枚举较高帧率，选可用档位并在检测端抽帧。两台同为 USB 2，换一个蓝色插座也不能据此假定获得独立带宽。[ROS USB 相机驱动的多相机与格式说明](https://github.com/ros-drivers/usb_cam)
2. 两台各自在实际分辨率下做标定；量取底盘到云台底座、两转轴到镜头、灯头相机到灯轴的安装变换，结合底盘两轴在曝光时的实际角度得到相机到 `base_link` 的变换，实测标签边长。硬件启动用 `use_sim_time=false`。将底盘和灯头驱动的 Image 与 CameraInfo 分别重映射到 `/base_camera/vision/{image,camera_info}`、`/head_camera/vision/{image,camera_info}`。每一路的图像与内参须同尺寸、同光学坐标系、同时间戳，且内参模型为 `plumb_bob`。驱动输出实测内参，绕开从仿真水平视角合成的内参节点。两台独立 USB 相机之间的比较按最近时间戳和实测容差配对。[阶段 7A 数据流](../../stage_07a_base_camera/README.md) · [原有检测器的匹配条件](../../stage_03_target_tracking/ros2_ws/src/lighting_tag_perception/lighting_tag_perception/detector_node.py)
3. 底盘相机检测标签 36h11、ID 0，经曝光时的相机位姿换算后驱动 `/target/status` 和对准；灯头图像只做核对。记录静止、升降、转弯时的检测帧率、端到端延迟、欠压与温度。遮住底盘相机时，即使灯头仍能看到标签也应进入原设计的丢失保持。定量评估灯斑还需测灯轴与相机偏差或直接观察靶面光斑，单看中心像素只能判断视线。[阶段 7A 验收设计](../../stage_07a_base_camera/README.md)

## 后续激光雷达

候选 **SLAMTEC RPLIDAR A1M8 开发套装**（含厂家 USB 适配板），美国 Adafruit 标价 $99.95。装在底盘刚性支架并检查杆体、线束遮挡的扇区。上装雷达由独立供电集线器连接 Pi，以厂家 `sllidar_ros2` 的 A1 启动配置发布 `/scan`，再接入底盘里程计与 Nav2。A1M8 数据表把扫描核心和电机分列，核心启动最高 600 mA、运行最高 350 mA，电机在 5 V 下典型 100 mA、最大未给。选购时核单口电流限值、实测套装冷启动峰值与最小端电压，核算后再启用双相机、雷达并发。[厂家表 2-8](https://bucket.download.slamtec.com/7fe7e3656e811ab1a645753af40809f05fa7ddcd/LD108_SLAMTEC_rplidar_datasheet_A1M8_v2.4_en.pdf) · [厂家 ROS 2 驱动](https://github.com/Slamtec/sllidar_ros2) · [美国套装报价](https://www.adafruit.com/product/4010)
