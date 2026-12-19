# Lab 5 迷宫｜在 bot 上从 A 出发，见 Tag 左转

把 USB 相机插在车上的 bot，保持标定时的安装位置。相机、底盘、图像校正、AprilTag 识别、导航、避障和文件记录都在 bot 上运行。工作站只用来传 ZIP、显示文字终端和取回结果。实验过程中拔掉网线或 SSH 断开，已在 bot 持久终端中启动的这一轮会继续。需要立即停车时，可在 bot 本机的控制窗口按 Ctrl+C，或使用实验室的实体停车措施。

每一轮把两轮中点放在 A，车头朝第一段走廊。A 可以看不到 Tag。默认用 3 号触发，车心前方还剩 40 cm 时原地左转 90°，再走 20 cm 停车。1、2、3 号中每张看到的都会建图。原版和联合版使用包里的各自 `R_T_C`，都用交接的 1280×720 内参。

## 1 · 工作站终端，传包并登录一次

把最新版 `Lab5_Field_Kit.zip` 放在 Ubuntu 工作站的 `Downloads`，打开一个普通终端。下框使用示例地址，请按现场设备修改第一行。按提示输入 bot 的密码。

```bash
BOT=pi@198.51.100.25
scp "$HOME/Downloads/Lab5_Field_Kit.zip" "$BOT:Lab5_Field_Kit.zip" &&
ssh "$BOT"
```

看到 `pi@…` 提示符后，后面的命令都输在 bot 上。若网络连 ZIP 都传不动，可用 U 盘把 ZIP 复制到 bot 用户的主目录，文件名保留 `Lab5_Field_Kit.zip`，直接用 bot 自己的键盘和终端从第 2 步开始。

## 2 · 同一终端，在 bot 上准备一个新场次

结束上一次仍在运行的导航、底盘驱动和相机驱动，腾出车和 USB 相机。只在开始一个新场次时复制下框。`66` 是这台车上次最后使用的 ROS domain，老师分配了别的数字就只改这里。这个设置会自动传给本场次的所有节点。

```bash
kit=$(mktemp -d "$HOME/Lab5_Maze_XXXXXX") &&
python3 -m zipfile -e "$HOME/Lab5_Field_Kit.zip" "$kit" &&
source "$kit/Lab5_field_tools.sh" &&
setup_lab5 66 &&
open_maze_console
```

看到 `BOT READY`、`localhost=1` 和保存目录，接着底部出现 `drive`，说明已进入 bot 上的持久终端（tmux）。原有课程包仍在 `~/create_ws`，迷宫包单独放在 `~/lab5_field_ws/`。整个场次只需开这一个文字终端。

这份 ZIP 针对实验室 Ubuntu 22.04 ARM64 bot，使用车上已有的 ROS 2 Humble 和课程 Create 2 驱动。脚本先检查本机程序。需要时自动将包内的 ARM64 识别、相机和 tmux 运行文件解压到本场次的工作区，无需在线下载，也无需 sudo。若报 `create_msgs` 或 `create_bringup` 缺失，确认登录的是课程 bot，并加载那台车的课程工作区。

## 3 · 在 drive 窗口开底盘、相机和识别

```bash
start_maze_sensors
```

这条命令自己新开一个名为 `sensors` 的后台窗口，`drive` 仍可输入。它选择支持 1280×720 的 USB 设备；如果列出多个，输入车载相机旁的序号。底盘、相机、单路灰度图校正和 Tag 识别都从同一份本机环境启动。底盘启动后等几秒再做下一步。

## 4 · 车先停着，确认指定 Tag 的观测连续

先把一张已知 ID 的纸正对相机，四个角都入镜，保持约 15 秒。纸可以临时拿在手里。下面检查 3 号；要跑 1 号或 2 号，把数字改成对应 ID。

```bash
maze_check 3
```

依次看 `[1, 2, 3]`、`MATCH: 1280x720`、`Odometry` 和 `Bumper` 时间戳，随后是 12 秒实测的新帧数及最长断档。`TAG STREAM OK` 表示静止测试中一直有可用测量。`INTERMITTENT` 时看断档持续了多久，偶尔短暂停顿仍可跑，车可能短时进入 `WAIT_TARGET`。若长时间断档或出现 `NO STREAM`，先做第 8 步。测试后拿走临时纸，让迷宫里固定的 Tag 留在原位。目标在 A 可以不入镜。

## 5 · 在 drive 窗口，从 A 跑原版或联合版

把两轮中点放回 A，车头对准走廊。每次只运行一框。**原版**用下面这条。

```bash
run_maze classic target_tag:=3 turn_distance_m:=0.40 after_turn_m:=0.20 max_approach_m:=1.20
```

**联合版**用下一条。等上一轮退出，把车重新放回 A，底盘、相机和识别可以保持运行。

```bash
run_maze joint target_tag:=3 turn_distance_m:=0.40 after_turn_m:=0.20 max_approach_m:=1.20
```

| 参数 | 怎么改 |
|---|---|
| `target_tag` | 填 1、2 或 3。只有指定 ID 触发左转。三张纸均为 36h11，黑框外沿边长 13.6 cm。 |
| `turn_distance_m` | 从两轮中点沿车头方向量到目标的剩余距离，单位米。`0.40` 就是前方还剩 40 cm。 |
| `after_turn_m` | 转完后沿新方向再走的距离。`0.20` 就是 20 cm。 |
| `max_approach_m` | 第一段允许车离 A 的最大距离。`1.20` 是 1.20 m。达到上限仍未触发时停车保存。 |

完成时会依次看到 `APPROACH → TURN_LEFT → FORWARD_AFTER_TURN → STOPPING → COMPLETE`。看到 `Tag 3 now mapped in A` 表示 3 号已建图。`AVOIDANCE` 是红外/保险杠避障接管，`WAIT_TARGET` 是在等有效的目标测量。`APPROACH_LIMIT`、`TIMEOUT`、在 `drive` 按 Ctrl+C 的 `INTERRUPTED` 都会保存当轮已有数据。

## 6 · 如果 SSH 断开，回到原来的控制窗口

在工作站新开普通终端，重新登录。用 bot 本机键盘时直接执行第二框。

```bash
ssh pi@198.51.100.25
```

```bash
source "$HOME/.lab5_bot_maze.env" && open_maze_console
```

这会回到原来的场次。底栏若选中 `sensors`，先按 Ctrl+B，松开，再按 N 切回 `drive`。若这一轮已经完成，输入 `show_maze_results` 即可查看。主动离开而让车继续时，按 Ctrl+B，松开，再按 D。需要中止当前行驶时，在 `drive` 按 Ctrl+C。

## 7 · 在 bot 保存，在工作站取回

最后一轮退出后，在 `drive` 复制整框。第一行列出实际触发 ID、剩余距离、转角、转后行程，以及各张 Tag 的完整矩阵。最后一行打印结果包的绝对路径。

```bash
show_maze_results
stop_maze_sensors && pack_maze_results
```

在**工作站新开一个普通终端**（提示符应是工作站，不能是 `pi@…`），复制下框。日期写入本地文件名，每次带回的结果可单独保留。若网络仍不可用，把 bot 屏幕上 `Take this file home:` 后面的 `.tar.gz` 拷到 U 盘即可。

```bash
mkdir -p "$HOME/Downloads"
scp pi@198.51.100.25:lab5_runs/latest_maze_results.tar.gz "$HOME/Downloads/Lab5_maze_$(date +%Y%m%d_%H%M%S).tar.gz"
```

每轮原始文件在 **bot** 的 `$LAB/tag_turn/classic_…/` 或 `joint_…/`。在 bot 的 `drive` 输入 `echo "$LAB"` 可查看场次目录。打包完成后，在 `drive` 输入 `exit` 可结束该场次的终端；原始文件继续留在 bot 上。

| 文件 | 回来分析什么 |
|---|---|
| `run.json` | 本轮方法、完整 `R_T_C`、目标和距离设置。 |
| `trajectory.csv` | 从 A 出发的纯里程计和视觉修正轨迹、航向、状态和速度。 |
| `tag_observations.csv` | 逐帧 Tag ID、拍摄及接收时间、观测延迟、前向距离、采用或拒绝原因。 |
| `tag_map.yaml` | 三张纸相对 A 的 `O_T_M1`、`O_T_M2`、`O_T_M3`；未成功建图的值是 `null`。 |
| `summary.json` | `route_complete` 表示路线走完，`all_three_mapped` 表示三张齐全，`map_complete` 对应 1、2 号。还包含触发 ID 和实际行程。 |
| `checks/`、`ros_logs/`、内参与三份配置 | 静止检测、传感器日志、相机实测参数及本轮识别、标定和避障设置。 |

## 8 · 相机或 TF 断续时，先停在原地检查 bot

若车在跑，在 `drive` 按 Ctrl+C 等它保存。保持 `sensors` 运行并让目标纸在视野内。仍在 `drive` 复制下框。两项分别实测 12 秒，看 `Image and CameraInfo with exactly the same stamp` 和年龄。

```bash
check_dir=$(mktemp -d "$LAB/checks/vision_XXXXXX")
python3 "$LAB/inputs/lab5_check_vision.py" --stage raw | tee "$check_dir/raw.txt"
python3 "$LAB/inputs/lab5_check_vision.py" --stage rect | tee "$check_dir/rect.txt"
tail -n 35 "$(ls -t "$LAB"/checks/sensors_*.txt | head -1)"
```

- 原图为零，或日志报 `No such device (19)`：检查 bot 的 USB 插头。复制下框，会重新枚举设备，即使它从 `/dev/video0` 变成 `/dev/video1` 也能重新选择。
- 原图有配对而校正图没有：查看上框显示的 `lab5_rectify` 或检测节点启动错误，关闭上次实验留下的重复进程，再重启本场次的传感器。
- 校正图持续有配对而 `maze_check` 没有新 TF：检查纸的 36h11 图案、ID、四角是否入镜及 `MATCH: 1280x720`。若出现 `INTERMITTENT`，观察本机传感器日志和 CPU 负载，先关闭图像查看器等额外进程。
- `WAIT_ODOM` 或 `WAIT_BUMPER`：检查 `sensors` 里底盘是否显示 `[CREATE] Ready.` 并确认底盘通电。

```bash
stop_maze_sensors && start_maze_sensors
```

等底盘和相机启动后，重新执行 `maze_check 3`（或实际目标 ID）。查看实时传感器窗口时按 Ctrl+B，松开，再按 N；同样操作回到 `drive`。
