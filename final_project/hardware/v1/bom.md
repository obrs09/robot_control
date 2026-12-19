# 采购清单与分阶段预算

**双云台更新。** 下表按原单云台计算。底盘增加云台、反馈和安装配件约 $54–79；若一并购买 21 A 台架电源与配套插接件，合计增量约 $151–176，不含主配电升级。新方案先查[双云台选件与增购](dual-gimbal.md)。

**先搭双相机和控制器约 $265–289。** 采用二手 Roomba 650、可反接的两线杆、两轴 PWM 舵机和 2.5 W 灯时，补齐接线、急停、限位、机架后约 **$801–1,164**。若所列独立上装电池适合实测负载和底盘重心，移动版约 **$1,107–1,505**。均为 2026-11-13 查阅的美国市场美元标价或标明的工程估价，未含税、运费、加工人工。最后一表列出可能必须追加的设备。

| 采购阶段 | 本阶段新增 | 累计 |
|---|---:|---:|
| 已有云台、杆和 12 V / 5 A 电源 | $0 | $0 |
| A · Pi、双相机、Pico、U1 和配件 | $265.43–289.43 | $265.43–289.43 |
| B · 底盘、上装运动与照明、配电和机械安装 | $535.22–874.22 | $800.65–1,163.65 |
| C · 候选独立上装电池、充电器、稳压器、线束和固定件 | $306.03–341.03 | $1,106.68–1,504.68 |

阶段 A 按台架有经过核实的 12 V 稳压源、受保护的试验引线或可借 Pi 官方电源估算。阶段 B 覆盖固定高度对准、键盘轮控和独立升降点动。若杆自带可读反馈，可继续做边升降边对准；无反馈时需增加下表的位置测量。动工前先核对两根线是否真是可反接的电机线，以及两轮线束能否可逆转接。[工作条件与通电顺序](README.md)

## 已有

| 数量 | 实物 | 新增费用 | 先核查 |
|---:|---|---:|---|
| 1 套 | Yahboom 云台，订单 ASIN B0BRXVFCKX | $0 | 厂家货号 6000301355，两只舵机/支架是否齐、是否附额外控制板，核接头朝向。[型号与引脚](gimbal.md) |
| 1 根 | 标称 12 V 电动伸缩杆 | $0 | 控制盒、针位、电流/占空比、行程、反馈和静止持重。 |
| 1 个 | 标称 12 V / 5 A 电源 | $0 | 是稳压直流适配器、充电器还是受保护便携输出，核极性、端子和可持续电流。 |

## A · 台架必需、可先采购

| 数量 | 型号及用途 | 单价 | 行小计 |
|---:|---|---:|---:|
| 1 | Raspberry Pi 4 Model B 4 GB，主机。美国页面列有货。[Adafruit #4296](https://www.adafruit.com/product/4296) | $120.00 | $120.00 |
| 2 | Arducam **B0332**，底盘/灯头各一台；配套 1 m USB 数据线随相机。核交期，若买美国 RobotShop 当次列 $63.12/台、待补货。[厂家 $49.99](https://www.arducam.com/blog/product/arducam-100fps-global-shutter-usb-camera-board-1mp-720p-ov9281-uvc-webcam-module-with-low-distortion-m12-lens-without-microphones-for-computer-laptop-android-device-and-raspberry-pi/) · [RobotShop](https://www.robotshop.com/products/arducam-120fps-global-shutter-usb-camera-board-1mp-ov9281-uvc-m12-lens) | $49.99 | $99.98 |
| 1 | Raspberry Pi Pico RP2040，SC0915，Adafruit #4864 标 $4，按所选变体核交期；若选 DigiKey 同款 $4.59，则总价加 $0.59。[Adafruit](https://www.adafruit.com/product/4864) · [DigiKey](https://www.digikey.com/en/products/detail/raspberry-pi/SC0915/13624793) | $4.00 | $4.00 |
| 1 | U1 · Konnected DC → USB-C PD 直头成品，给 Pi 默认 5 V / 3 A，输入范围 10–30 V。原装公头，箱温超过 35 °C 时须重新选型。[厂家参数及报价](https://konnected.io/products/usb-pd-type-c-dc-fast-charge-power-converter) | $20.45 | $20.45 |
| 1 套 | microSD 卡 32–64 GB、散热片与通风保护壳；估价。采用主动风扇时核 5 V 支路负载。 | $15–30 | $15–30 |
| 1 套 | 1 根 USB-A → Micro-B **数据线**接 Pico、排针/焊接辅料；估价。相机线不在这里重复计。 | $6–15 | $6–15 |
| | **A 小计** | | **$265.43–289.43** |

## B · 完整台架和装车必需，按确认条件采购

| 数量 | 型号及下单条件 | 单价 | 行小计 |
|---:|---|---:|---:|
| 1 套 | 二手 **iRobot Roomba 650**，含原板、电池、Home Base 和配套电源。先看底标、七针口、状态及充电测试。$134.99 为单个卖家样本，电池健康待验。[美国在售样本](https://www.ebay.com/itm/397600657199) · [底盘说明](base.md) | $134.99 | $134.99 |
| 各 1 | OI 线束：FTDI **TTL-232R-5V-WE** 加 Adafruit **#2438** 七针线。已有原装 Create 2 USB 线可省该项。[FTDI](https://www.digikey.com/en/products/detail/ftdi-future-technology-devices-international-ltd/TTL-232R-5V-WE/2003494) · [七针线](https://www.adafruit.com/product/2438) | $23.80 + $6.95 | $30.75 |
| 1 | U2 · HOBBYWING UBEC 10A **30603003**，厂家报 10 A 连续、15 A 瞬时。核实两舵机后固定在 **6.0 V 档**，并复核随件线束的单支路额定。[美国厂家页](https://www.hobbywingdirect.com/products/ubec-10a) | $24.99 | $24.99 |
| 1 | U3 · Pololu D24V5F3 **#2842**，在舵机 6 V 动力侧生成 3.3 V 给缓冲器 U4。[厂家](https://www.pololu.com/product/2842) | $8.95 | $8.95 |
| 1 套 | U4、U5 各一只 **Nexperia 74LVC125AD** SO14，配两块转接板、去耦/下拉等无源件、两只 2N3904 和各自的偏置电阻（按轴保险后的有电状态使能 PWM）。此行按套估价。U5 用于两线杆方案。[带 Ioff 的确切型号](https://assets.nexperia.com/documents/data-sheet/74LVC125A.pdf) | $8–18 | $8–18 |
| 1 | 首版灯 **MR11-NW3SMD-30-V2**，4000 K、30°、240 lm、2.5 W、12 V AC/DC，若已有合适灯具可扣减。[厂家报价](https://www.superbrightleds.com/mr11-led-bulb-25-watt-equivalent-12v-ac-dc-bi-pin-led-spotlight-bulb-240-lumens) | $6.59 | $6.59 |
| 1 套 | 匹配 GZ4 双针灯座、额定能接断 12 V DC 灯负载的 S3；估价。 | $6–15 | $6–15 |
| 1 | H1 · **Pololu G2 18v17 #2991**。仅用于能反接换向的双线有刷电机，待核极性、连续/峰值电流和限流范围。含板上端子，VREF 设定电阻及零散电容计入线材辅料。[厂家](https://www.pololu.com/product/2991) | $44.95 | $44.95 |
| 1 套 | 上下行程开关各 1、相应功率二极管各 1、安装片。条件例 **Omron Z-15GW22-B × 2**（$19.75/只），NC 的 14 V DC 电机负载为 5 A。若实测/厂家数据不满足，换可分断该电流的器件。此行含两只开关及配件估价。[报价](https://www.digikey.com/en/products/detail/omron-automation-and-safety/Z-15GW22-B/206330) · [方向与选型](lift.md) | $45–65 | $45–65 |
| 1 套 | S0 总断、J1 互斥输入及配电端子，F0、FPi、FC、FG、FM、FL 支路保险或保险座，另含 6 V 侧 **FPan、FTilt、Fbuf**；估价。选用直流额定，电池侧 FB 在 C 项。 | $35–70 | $35–70 |
| 1 套 | 铜导线、对应针位的舵机/推杆接插、压接端子、热缩/标记、应力释放、电机端储能电容和设定电阻等。按全长往返压降、连接器电流和线束温升定规格；估价。 | $25–55 | $25–55 |
| 2 侧 | 左右轮各 1 套原机可还原转接，只有已辨识的电机导体经过停机触点。按实际弹片或插接形态制作，估价；两只动力继电器在下方停机组计。 | $5–15/侧 | $10–30 |
| 1 套 | 结构、左右配重与固定件：承力底板、杆座/导向、紧固件、底盘和灯头相机固定架、灯头防护和随动线夹；估价。移动电池自身固定带在 C 项。 | $40–100 | $40–100 |
| 1 套 | 台架替代配重、轮载滚筒/地面反射面、机械防倒/支撑材料；实验室已有可减免。此为固定试验用材，带载运行所需的失电防坠件另核。 | $25–65 | $25–65 |
| 1 套 | 实体停止与许可链，包括下方明细的六只继电器、S1/S2、W1 逻辑、相应底座和承流板。材料工程估价。[线圈与触点条件](stop.md) | $90–205 | $90–205 |
| | **B 小计** | | **$535.22–874.22** |

### 停机组包含哪些件

按组装预算统一计 **$90–205**。这组以工况允许所列候选、实验室自行装配为前提，正式选型前需核实每一组直流感性分断与电容浪涌额定；改工业接触器、工业安全继电器或购买成品控制箱时另询价。

| 数量 | 组件 | 核价或规格依据 |
|---:|---|---|
| 各 1 | S1 锁止型直接断开 NC 急停、S2 弹簧复位先断后合 NC/NO 使能按钮 | 选与线圈组电压、电流和直流感性分断能力匹配的接点块。 |
| 1 套 | W1 可重触发定时电路含 TI **SN74LVC1G123**、上电复位监控 **MCP120T-300I/TT**、10 kΩ 上拉与 100 nF 去耦、合适的 3.3 V 栅驱动 MOSFET、定时 R/C、栅电阻与下拉、续流器件及小板 | [TI 芯片与数据表](https://www.ti.com/product/SN74LVC1G123) · [Microchip 监控器资料](https://ww1.microchip.com/downloads/aemDocuments/documents/APID/ProductDocuments/DataSheets/11184d.pdf) |
| 2 | W1 输出和 KZ 各用 Omron **LY2-DC12**，另需两只对应 8 脚底座和固定卡扣 | 核到 $16.86/只，即两只 $33.72（已包含）。[DigiKey](https://www.digikey.com/en/products/detail/omron-automation-and-safety/LY2-DC12/126870) |
| 1 | KA · Omron **MY4Z-CBG DC12** 或具有同等微小负载、线圈驱动能力和独立极数的型号，配对应底座 | 须有专用于 3.3 V 小电流读回的独立极。[厂商条件](https://www.fa.omron.co.jp/product/item/MY4Z-CBG_DC12/en/) |
| 2 | KL + KR · **G2R-1-E DC12**，每轮一只并分别绝缘。另需承流 PCB、抑制器和端子 | 对照实机轮电流、双向灭弧，合格才选用。[DigiKey](https://www.digikey.com/en/products/detail/omron-electronics-inc-emc-div/G2R-1-E-DC12/153649) |
| 1 | KM · 12 V 线圈的常开动力触点，候选 **G8N-1 DC12**；含线圈抑制，必要的实际电容接通能力需查证 | G8N 系列有规定电机试验负载；先以总包络与承流方式决定型号。[厂家数据表](https://components.omron.com/us-en/asset/datasheet_pdf/J248-E1.pdf) |

## C · 移动供电，在负载和重心验证后采购

原机电池继续供轮组/主板，原座继续只充原机。下列电池和 Victron 两件合重 **3.2 kg**。先用等重配重做低杆/高杆倾覆与刹停测试，并按推杆启动峰值核电源余量。若已有电源经确认能独立移动、受保护并满足最坏负载和续航，则可省相应项目。

| 数量 | 候选件 | 单价 | 行小计 |
|---:|---|---:|---:|
| 1 | Bioenno **BLF-1215A**，12 V 15 Ah LiFePO₄，有保护板，Battery Only 选项。[厂家](https://www.bioennopower.com/products/12v-15ah-lifepo4-battery-pvc) | $149.99 | $149.99 |
| 1 | Bioenno **BPC-1504DC**，14.6 V / 4 A，按电池充电口选 DC 插头。若购带充电器套装则改按整套询价。[厂家](https://www.bioennopower.com/products/lithium-12v-4amp-lifepo4-battery-charger) | $24.99 | $24.99 |
| 1 | Victron Orion-Tr **ORI121222110** 隔离型 12/12-18 A DC/DC，输出设 12.0 V，经 J1 接上装总线。下行带重时还要检查回生。[规格](https://www.victronenergy.com/upload/documents/Datasheet-Orion-Tr-DC-DC-converters-isolated-100-250-400W-EN.pdf) · [美国报价](https://commongroundmarine.com/products/victron-energy-ori121222110-victron-orion-tr-dc-converter-12-12-18-a-220w-isolated) | $111.05 | $111.05 |
| 1 套 | 电池近端 FB 及保险座、匹配放电口及转换器的高电流线束/压接、绝缘盖、独立电池托盘与紧固带；估价。 | $20–55 | $20–55 |
| | **C 小计**（前三件 $286.03） | | **$306.03–341.03** |

## 条件性追加与后补

| 何时需要 | 数量与采购内容 | 新增费用 |
|---|---|---:|
| 边升降边对准而杆没有可靠高度反馈 | 1 套覆盖实际行程的绝对位移传感器、标定尺和 3.3 V 信号调理。可自制拉线电位计，示例 am-2618h 只含机械零件，另需多圈电位计和外壳；选足够行程和安装余量。[厂家套件范围](https://andymark.com/products/string-potentiometer-hardware-kit) | 简易自制估 $25–100；工业成品按行程报价 |
| 带载断电会下滑或灯头下垂 | 1 套按实测载荷和作用力矩选的常闭制动、防坠、平衡或锁止机构；计入实际装车重量。固定试验的支撑件已列 B。 | 依结构报价 |
| 实测回生、分断过压或合闸浪涌超限 | 1 套按波形与能量选的双向瞬态保护、预充或负载侧泄放与制动电阻。短脉冲示例 Pololu #3771 仅适配阈值合适、偶发短脉冲的母线；持续下放按热功率另配。[厂家限制及 $15.98 参考](https://www.pololu.com/product/3771) | 按测试报价 |
| 12 V / 5 A 并发余量不足或现有物为充电器 | 固定台架借用稳压限流源或按实测持续/峰值另配。Pi 可单独用 5.1 V / 3 A 官方 USB-C 适配器，与 U1 互斥。[Pi 官方电源报价入口](https://www.adafruit.com/product/4296) | 专用 Pi 台架电源 $8.74；大功率台架源待选 |
| 底盘或杆状态不同 | 如二手底盘电池失效，按实物选原机匹配包；带控制盒的杆优先用厂家接口，**以适配接口取代 B 内的 H1、U5 及相应限位方案**；若另用了成品灯，扣除本表 MR11 和不需要的灯座。 | 核实后按差价重算 |
| 后续避障 | RPLIDAR A1M8 开发套装含 USB 适配板 1 个 $99.95；Raspberry Pi USB 3 Hub 1 个 $15；独立 5 V/3 A 降压 1 个（可用通过温升测试的第二个 U1）$20.45。另估固定件、支路保险和线束 $5–15。实测每口启动余量及上行无回灌。[雷达](https://www.adafruit.com/product/4010) · [集线器](https://www.adafruit.com/product/6012) | $140.40–150.40 |
| 需验证实际轴角 | 每轴 1 个适配的绝对角度传感器及安装件。实测灯头图像仍独立核对指向。 | 按云台安装面报价 |
| 分步通电与定额测量 | 借用 1 套万用表、带限流源、USB-C 负载表、直流电流探头或分流器加示波器、温度探头、标尺/秤、绝缘探头和压接工具。按仪器的最大电压、电流和接地形式使用。 | 借用 $0；购置另询 |
