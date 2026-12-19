# 底盘选型与 OI 接线

**首选二手 iRobot Roomba 650 整机，带原控制板、匹配电池和 Home Base。** 先核对底部型号、圆形七针口和充电实测。iRobot 确认教育版 Create 2 以 650 为原型。两者可沿用同一套 OI 协议设计，但 650 的顶盖没有教育版的可钻孔标记，二手机的固件、改装和电池状况也要逐台验收。[iRobot Create 2 FAQ](https://github.com/iRobotSTEM/CreateDocs) · [iRobot 600 系列产品资料](https://media.irobot.com/download/00566.0114.Brooklyn600SeriesFactSheet_NoPricing.pdf)

## 三个可落地的选择

| 底盘 | 控制与扩展 | 立杆安装与采购取舍 |
|---|---|---|
| **Roomba 650** | 差速原板闭环，七针 Mini-DIN，0–5 V TTL 串口。Pi 通过 USB 转换器发送轮速，从 OI 取左右编码器计数、碰撞、悬崖和电池状态。相机、升降、云台和雷达接上装。 | 家用顶盖没有已核实的立杆载重额定值。本次美国在售实例为二手 **$134.99**，卖家列入电池、底座、电源线，未给出 OI 或电池容量测试。先确认这两项。[美国卖家实物条目](https://www.ebay.com/itm/397600657199) · [iRobot OI 规格](https://www.adafruit.com/datasheets/create_2_Open_Interface_Spec.pdf) |
| **Create 2** | 同系列 OI、原电池、Home Base。如果能借到带 USB 线的整套，可直接复用下面的线路。 | 绿顶盖有安装标记。iRobot 已停售。曾参与测试的 iRobot 员工个人报告约 9 kg，条件是平地、负载放在尘盒内或紧贴机顶。此数缺少厂家对高杆的额定承诺，也不能转用到 650 上。优先借用现成设备，二手成交价随附件而变。[iRobot 旧产品说明](https://github.com/iRobotSTEM/CreateDocs) · [试验者原文](https://robotics.stackexchange.com/questions/5132/what-is-the-maximum-payload-weight-for-create-2-can-i-use-old-create-accessories) |
| **Create 3** | 原生 ROS 2 Humble H 系列固件，通过 Wi-Fi 或厂家指定的 USB 以太网连接，可以直接收 `/cmd_vel` 并发 `/odom`、惯性和危险状态。相机接 Pi。保留原智能电池和底座。 | 厂家给出默认加速度下、载荷重心位于底盘重心正上方时的 9 kg 建议上限，可装后脚轮和安装板。USB 输出 5 V/3 A，原电池扩展口为未稳压标称 14.4 V/2 A。两者均不承担未测峰值的升降杆。若实验室已有整机，这是更省接口开发的方案。Adafruit 的 $449.99 条目标明已停止进货。[机械说明](https://iroboteducation.github.io/create3_docs/hw/mechanical/) · [电气规格](https://experience.irobot.com/hubfs/Create%203/Create-3_DataSheet.pdf) · [Humble 固件](https://iroboteducation.github.io/create3_docs/releases/overview/) · [控制 API](https://iroboteducation.github.io/create3_docs/api/moving-the-robot/) · [美国销售状态](https://www.adafruit.com/product/5424) |

价格按 2026-11-13 查询的美国市场美元列示，未计税费运费。选 Create 3 时，优先用 Wi-Fi 将两套电源分开。若改有线，按厂商的 USB 角色和转接方式实施，单独供电的 Pi 不经第二条路径并接 5 V。其 `/e_stop` 是 ROS 服务。选择此机型仍须验证独立的牵引动力硬切后才能带高杆行驶。[Create 3 网络连接](https://iroboteducation.github.io/create3_docs/setup/network-config/) · [Create 3 急停服务](https://iroboteducation.github.io/create3_docs/examples/actuators-cli/)

## 650 逐线核对

**针号一律从机身上方看机器人母座。** 手册图中 6、7 靠近底盘外缘。公头焊接侧可能镜像，线材厂商甚至可能采用另一套编号。断开电池和 USB，按 OI 手册第 3 页的母座图用万用表核对每一芯，做标记后再焊。若实物口与图不一致，保留接头照片，停止接这组线。[厂商母座图与串口电压](https://www.adafruit.com/datasheets/create_2_Open_Interface_Spec.pdf) · [厂商制作线缆说明](https://cdn-shop.adafruit.com/product-files/2438/Create_2_Serial_to_USB_Cable_Creation.pdf)

| 从 | 到 | 核对 |
|---|---|---|
| Pi USB-A 主机 | FTDI `TTL-232R-5V-WE` USB-A 插头或完整的 iRobot Create 2 USB 线 | 由 Pi USB 给适配器供电。先做 TX–RX 本地回环，再接底盘。 |
| 适配器 TXD | 机器人母座 **3 RXD** | 发向机器人，0–5 V TTL。 |
| 机器人母座 **4 TXD** | 适配器 RXD | 机器人发送，适配器输入须耐 5 V。 |
| 机器人母座 **6 或 7 GND** | 适配器 GND | 串口的信号回路，禁止用它承载上装功率回流。 |
| 机器人母座 **1、2 Vpwr** | 各自留空并绝缘 | 两针共用 PTC，手册给出合计连续上限 200 mA，峰值不超过 500 mA。不得由此给 Pi、灯、舵机或杆供电。 |
| 机器人母座 **5 BRC** | V1 留空并绝缘 | 默认 115200、8N1、无流控，手动按键唤醒；此前被改过波特率的设备另核查 19200。 |
| 适配器 VCC、RTS、CTS，以及未使用的芯线 | 各自绝缘 | 拒绝直接接到 Pi 3.3 V GPIO 的方案，也不可选用传统 ±RS-232 的 DB9 转换器。 |

可采购 **FTDI TTL-232R-5V-WE $23.80 + Adafruit #2438 七针电缆 $6.95 = $30.75**，两家商品页查询时均显示有货，另备热缩管和应力释放夹。#2438 只是线缆，需结合转换器。原装 Create 2 USB 线可替代这两件，本次查到的 $29.99 条目已售罄。[FTDI 电缆与报价](https://www.digikey.com/en/products/detail/ftdi-future-technology-devices-international-ltd/TTL-232R-5V-WE/2003494) · [Adafruit 七针线](https://www.adafruit.com/product/2438) · [原装线售罄记录](https://www.ebay.com/itm/366225982282)

## 牵引动力、键盘与充电验收

1. **台架先读状态。** 将整车固定在护栏内，断开牵引使能，经 OI 发送 Start（128），进入 Passive。读取电池电压（包 22）、碰撞/落轮（7）、OI 模式（35），手动转动一侧驱动轮，观察包 43/44 的对应计数变化。原传感器反应正常后，才做受控滚筒试验。试验架需要让轮胎承重、传感器看到地面，使 Safe 能正常工作。抬起轮子时 Safe 报落轮并停是预期现象。[iRobot OI 手册](https://www.adafruit.com/datasheets/create_2_Open_Interface_Spec.pdf)
2. **牵引硬切独立于 Pi。** 原主板到左右轮各做一个可还原的接头转接件；每侧只将一个已核实的电机绕组导体串过一个常开干接点，另一电机导体及所有编码器、落轮线路直通。两个触点彼此绝缘，同一急停许可链控制其线圈；上装电源丢失也应释放触点。需核对实物是否用弹片或接头、板端与电机端的针位、两方向断开时的电流和最高电压。选可双向分断、注明直流**电机/感性负载**能力的触点，按启动电流核定；可逆电机两端不能并普通单向续流二极管。保留原板到电池及充电触点的整套路径。无法确认两条轮绕组时，保持在固定架上。
3. **落地前实测急停。** 固定滚筒上分别发左右轮低速正转、反转，按急停证实两侧均失去驱动力，同时验证杆、云台的运动电源也断。断开后车轮允许滑行，记录带载停车距离。释放急停、重新插 USB、上装掉电恢复，都不能自行恢复牵引。先清掉旧命令，证实目标轮速为零，再手动重新使能。先在平地验证松键回零、串口断连和上位机失电各自的实际表现。OI 是命令接口，不能把 USB 拔线当成停车动作；一版运行时操作员应能直接触及硬急停。
4. **Humble 桥接。** 硬件版配置在人工使能后才执行 Start → Safe（131），只接受受限幅且仍然新鲜的 `geometry_msgs/Twist`。普通直行或差速转向可用 Drive Direct（145），字节顺序为右轮速度再左轮速度，单位 mm/s。编码器计算并校准 `odom → base_link`，碰撞触发上层停车，遇到保护转 Passive 后等待人工处置。AutonomyLab 的 Humble 驱动提供 `cmd_vel`、`odom` 和速度消息超时，但源码在启动与 `undock` 均主动进入 Full。选用该驱动时需更改这两条路径并复测实际模式。Full 会关掉原板的悬崖、落轮和充电器保护，桥内的超时也只在 Pi 和串口链路都可用时生效。[驱动接口](https://github.com/AutonomyLab/create_robot/tree/humble) · [驱动源代码](https://github.com/AutonomyLab/create_robot/blob/humble/create_driver/src/create_driver.cpp) · [OI 模式与传感器包](https://www.adafruit.com/datasheets/create_2_Open_Interface_Spec.pdf)
5. **充电。** 关掉清洁定时，保持刷辊和吸尘电机停用。先将车停稳，清零速度、撤销运动使能，在 Passive 或正常关机充电状态下手动放回匹配的 Home Base，确认原机充电指示、电池状态与温升。Safe 与 Full 都会结束充电。独立的上装电池用其配套充电器，台架 12 V 电源和原座均不能给两包并联充电。[OI 模式说明](https://www.adafruit.com/datasheets/create_2_Open_Interface_Spec.pdf)

## 满杆之前怎样判断稳定性

把上装电池贴近底板，把杆座连接到承力底板或支架，保留保险杠行程、落轮开关、悬崖探头及充电触点空间。记录各件质量、安装高度和偏心。用轮胎与脚轮的**实际接地点**画支撑多边形，量出整机重心投影到最邻近翻倒边的距离 (b) 以及重心高度 (h)。在水平硬地面，沿最不利方向的理想准静态临界加速度约为 **g × b / h**。侧向转弯加速度为 **v²/R**，制动也要检查。该估算未包含轮胎弹性、门槛、线束侧拉和杆体振动，速度上限由实测减速和轮荷决定。

先用低重心配重复现整机质量，固定防倒保护绳后，从杆完全收回开始，在限定的平地缓行、停车、小角速度转向，再逐段升杆重复。任何轮子卸载、后缘触地、底板弯曲或灯头明显摆动，都先降低杆高、重排质量或加强安装。行走时先锁低杆位；只有通过对应高度的负载和停车试验，才开放那个高度的运动范围。前向绕行和激光避障还需用实测安装外形、制动距离更新 Nav2 footprint 和速度限制。
