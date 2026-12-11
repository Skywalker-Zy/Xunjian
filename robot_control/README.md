# A2W 控制接口

## 键盘控制示例

在 VS Code Remote-SSH 的集成终端中运行。终端通过 Kitty 键盘协议报告按下和松开事件。Orin 通过固定有线网口 `enP8p1s0` 与 A2W 通信。

```bash
cd /home/achieving/robot_ws/robot_control
python3 src/key_control_demo/keyboard_control.py
```

出现 `Keyboard ready (live)` 后，按 `R` 站立并启用方向控制。程序启动无需传参。

| 按键 | 动作 | 速度或接口 |
| --- | --- | --- |
| `W` / `S` | 前进 / 后退 | `vx = ±0.3 m/s` |
| `A` / `D` | 左转 / 右转 | `vyaw = ±0.4 rad/s` |
| `Q` / `E` | 左移 / 右移 | `vy = ±0.4 m/s` |
| `R` | 站立 | `StandUp()` |
| `T` | 趴下 | `StandDown()` |
| `Space`（空格） | 软件停车并锁住方向控制 | `StopMove()`。按 `R` 重新启用 |
| `Esc` | 退出 | 结束键盘控制 |

方向键按住持续生效，松开时撤销该方向。松开最后一个方向键时调用 `StopMove()`。`R` 和 `T` 每次按下只触发一次。终端失焦或心跳超时会停用输入，恢复后需重新按 `R`。

### SDK2 调用

[keyboard_control.py](src/key_control_demo/keyboard_control.py) 读取终端按键，[a2_keyboard.cpp](src/key_control_demo/a2_keyboard.cpp) 通过 `unitree::robot::a2::SportClient` 调用 DDS 高层运控。开始运动前调用 `BalanceStand()`，随后用 `Move(vx, vy, vyaw)` 发送机体坐标系下的速度。`vx` 是纵向速度，`vy` 是横向速度，`vyaw` 是偏航角速度。

### 常见提示

- `Terminal heartbeat lost` 表示 VS Code 终端心跳超时。检查电脑到 Orin 的 SSH 链路。
- `Move failed: 3104` 或 `StopMove failed: 3104` 表示 DDS 请求回包超时。检查 Orin 到 A2W 的有线链路。若停车请求超时，用遥控器接管。

修改 C++ 代码后，可在本目录重新构建：

```bash
cmake -S . -B build
cmake --build build --target a2_keyboard -j2
```

## 实时状态示例

在 VS Code Remote-SSH 集成终端中运行以下命令。面板默认使用 `enP8p1s0`，每秒原位刷新约 10 次。按 `Ctrl+C` 退出并返回之前的终端画面。

```bash
cd /home/achieving/robot_ws/robot_control
./build/a2_status
```

面板显示运动状态、错误码、运控模式、步态编号、动作进度、XYZ 速度、偏航角速度、里程计位置、机身 IMU 姿态以及两块电池各自的电量。未收到或超时的数据会单独标记。

| 数据 | DDS 话题 |
| --- | --- |
| 速度、位置、运动模式和运动错误码 | `rt/lf/sportmodestate` |
| 机身横滚、俯仰和偏航角 | `rt/lf/lowstate` |
| SLAM 建图时的 XYZ 和坐标系 | `rt/unitree/slam_mapping/odom` |
| 主电池与第二电池的电量（SOC） | `rt/lf/bmsstate`、`rt/lf/secondary_bmsstate` |

源码在 [src/status_demo/a2_status.cpp](src/status_demo/a2_status.cpp)。持续读取数据使用 DDS 订阅。设备服务列表与服务开关由官方 `RobotStateClient` 另行提供。 [DDS 通信接口](https://support.unitree.com/home/zh/A2_SDK_Development_Guide/dds_service) · [设备状态服务接口](https://support.unitree.com/home/zh/A2_SDK_Development_Guide/robot_state_client_interface)

需要重新编译时，在项目根目录执行：

```bash
cmake -S . -B build
cmake --build build --target a2_status -j2
```

### 边建图边看坐标

在一个终端中运行官方 `keyDemo` 并按 `q` 开始建图，在另一个终端运行上面的 `./build/a2_status`。面板的「SLAM 建图 XYZ」直接读取 `nav_msgs::msg::dds_::Odometry_` 的 `pose.pose.position`，坐标系显示 `header.frame_id → child_frame_id`。未收到位姿或数据超时，XYZ 会显示 `--`。

建图过程中的位姿可能随着建图优化而修正。需要保存可重复使用的地图坐标点时，保存地图并初始化重定位后，再使用重定位数据采点。 [宇树 SLAM 与导航接口](https://support.unitree.com/home/zh/A2_SDK_Development_Guide/slam_and_navigation_service_interface)

## 只取建图位置

在 Orin 的 VS Code 远程终端运行：

```bash
cd /home/achieving/robot_ws/robot_control
./src/slam_position_demo/run.sh
```

每次运行都会结束上一轮建图。脚本先让本项目旧的位姿发布进程正常退出，再通过 `enP8p1s0` 调用宇树 `slam_operate` 的 `1901` 停止旧 SLAM 会话。待旧建图位姿停止发布后，调用 `1801` 启动新建图。终端原位刷新新会话的 XYZ（米）。按 `Ctrl+C` 退出时，脚本用 `1901` 结束本次会话。旧会话的未保存地图会随重启丢失。

建图脚本同步发布 ROS 2 话题 `/robot/slam_pose`，类型为 `geometry_msgs/msg/PoseStamped`。另开一个 Orin 终端查看消息。

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /robot/slam_pose
```

`pose.position` 是相对本次建图原点的 XYZ（米），`pose.orientation` 是姿态四元数。脚本直接沿用源消息的 `header.frame_id` 和 `header.stamp`，实测参考系为 `map`。脚本最多每秒发布 10 个新样本。数据无效或超过 1.5 秒未更新时，终端会提示，话题等待新的有效位姿。

已在官方 `keyDemo` 中启动建图时，可以运行 `./src/slam_position_demo/run.sh --listen-only`，订阅当前位姿并发布同一个 ROS 2 话题。此模式不会停止 SLAM 会话。

修改源码后，在项目根目录编译。

```bash
source /opt/ros/humble/setup.bash
cmake -S . -B build
cmake --build build --target slam_position -j2
```

### 建图定位、状态显示与位姿读取

1. 在项目根目录运行 `./src/slam_position_demo/run.sh` 启动建图并发布 `/robot/slam_pose`。ROS 2 程序可以直接订阅该话题。
2. 查看状态面板时，在另一个远程终端运行 `./build/a2_status`，关注「SLAM 建图 XYZ」和坐标系。显示 `--` 时等待新数据。
3. 自己的 C++ 程序先用 `ChannelFactory::Instance()->Init(0, "enP8p1s0")` 初始化 DDS，再用 `ChannelSubscriber<nav_msgs::msg::dds_::Odometry_>` 订阅 `rt/unitree/slam_mapping/odom`。在回调里读取以下字段。

| DDS 消息字段 | 含义 |
| --- | --- |
| `pose.pose.position` | XYZ 位置，单位为米 |
| `pose.pose.orientation` | 机身姿态四元数，按字段取 `x, y, z, w` |
| `header.frame_id` / `child_frame_id` | 位姿的参考系和机身坐标系，实测为 `map → base_link` |
| `header.stamp` | 源消息时间戳，用于识别新位姿和重复帧 |

每次重新开始建图都以本次建图坐标系为准。 [宇树 SLAM 数据接口](https://support.unitree.com/home/zh/A2_SDK_Development_Guide/slam_and_navigation_service_interface)

## A → B → C → D 直线路点示例

在 A 点把机身朝向本次建图坐标系的 +X。在 Orin 的第一个 VS Code SSH 终端启动建图，在第二个终端运行路点示例。以下平地命令会自动站立并开始行进。

```bash
cd /home/achieving/robot_ws/robot_control
./src/slam_position_demo/run.sh
```

```bash
cd /home/achieving/robot_ws/robot_control
./src/waypoint_route_demo/run.sh --flat
```

| 路点 | XY（米） | 动作 |
| --- | --- | --- |
| A | 0, 0 | 确认起点和朝向，站立，进入默认步态，前进 0.6 m/s |
| B | 0.700, 0 | 巡航上限 0.6 m/s |
| C | 2.000, 0 | 停稳后调用 \`BodyHeight(0.48f)\`，至少等 4 秒并确认高度稳定，再以最高 1.2 m/s 前进至 D |
| D | 4.500, 0 | 通过 D 的 X 坐标后调用 `StopMove()` |

程序订阅 `/robot/slam_pose`，路点只使用 XY，使用机身前向速度，横移和转向速度均为零。横向偏差超过 0.30 m 会提示，超过 0.60 m 会停车。C 和 D 使用各自的 X 坐标作为停车触发线。A 到 C 全程发送 0.6 m/s，到 C 直接停车。降高路线约在 D 点前 1.03 m 开始减速，最低 0.22 m/s。平地模式约在 D 点前 0.51 m 开始减速，最低 0.18 m/s。两种模式在 D 点前最后约 0.10 m 按最低速度前进。减速过程中遇到小幅位置回跳时保持当前速度上限。位姿超时 0.5 秒、位姿跳变、运动接口报错或终端退出时会请求停车。空格会锁定急停，优先调用 `Damp()`，本次运行结束。按键仅在运行路点程序的终端有焦点时有效，实机验证时保留实体遥控器接管。

程序等待站立动作完成，再调用 \`BalanceStand()\`，收到默认步态反馈后检查 \`StopMove()\`，通过后才发送速度。已经站稳且处于默认步态时跳过重新站立。

平地运行可加 \`--flat\`，保留 C 点停车并跳过降高。平地模式两段均为 0.6 m/s。带降高运行时省略 \`--flat\`，C 点默认使用已在平地原地验证的 \`BodyHeight(0.48f)\`，无需输入站立高度。需要覆盖参数时，\`--standing-height\` 接收实测站立高度（米），脚本传给接口的数值为该高度减 0.05。实测 \`0.48f\` 在静止时使运动里程计 Z 降低约 5.2 cm。脚本用运动里程计的 Z 变化判断是否已经降高且高度稳定，8 秒内无法确认时保持停车。降高后以非零速度行进的效果尚未实测。用 \`--dry-run\` 可以查看根据位姿触发的动作，程序不会初始化机器狗运动接口。

```bash
source /opt/ros/humble/setup.bash
cmake -S . -B build
cmake --build build --target a2_waypoint_route -j2
```


## 顶部伸缩杆与云台初始化

在 Orin 的 SSH 终端 A 中运行：

```bash
cd /home/achieving/robot_ws/robot_control
./src/init_lift_gimbal.sh
```

脚本同时启动 `lift/` 的顶部伸缩杆节点和 `gimbal/` 的云台节点。两个节点启动时会自动回零。看到伸缩杆和云台都打印回零完成后，保持终端 A 运行。需要结束时在终端 A 按 `Ctrl+C`，脚本会停止两个节点。

## 左侧机柜二维码扫描测试

将二维码放在机器狗机身左侧。在启动扫描前，可另开终端 B 订阅结果：

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /robot/inspection/left_qr/status --qos-durability transient_local
```

在另一个终端运行扫描：

```bash
cd /home/achieving/robot_ws/robot_control
./src/run_scan_left_qr.sh
```

也可直接运行 `./src/scan_left_qr.py`。两个入口都接受一个可选的正整数列号，省略时扫描第 1 列，例如 `./src/run_scan_left_qr.sh 2` 扫描第 2 列。程序会加载 ROS 2 环境并生成任务编号。

1. 伸缩杆回零，云台转到 `yaw=90°`、`pitch=55°`，开始识别二维码。
2. 低位俯仰从 `55°` 扫到 `0°`。伸缩杆升到光心离地 `1.90 m` 后，高位俯仰用约 `5 s` 从 `0°` 扫到 `-30°`。
3. 等云台俯仰回到 `0°` 并到位后，伸缩杆降到 `1.40 m` 并到位后，终端打印扫描完成，结果话题发布 `succeeded`。测试时可确认 `qr_codes` 包含放置的二维码内容。

低位扫描默认约 `10 s`，高位扫描默认约 `5 s`，每步等待云台到位。可在 `src/scan_left_qr.py` 顶部调整低位的 `SCAN_MAX_PITCH_DEG` 和 `SWEEP_SECONDS`、高位的 `UPPER_END_PITCH_DEG` 和 `UPPER_SWEEP_SECONDS`，以及两段共用的 `PITCH_STEP_DEG`。

结果话题的类型为 `std_msgs/msg/String`，内容为 JSON，包含 `request_id`、`state`、`stage`、`reason` 和本次识别的 `qr_codes`。状态包括 `succeeded`、`failed` 和 `cancelled`。程序同时把结果打印到标准输出的最后一行。扫描不预设二维码数量，同一轮内每种识别内容在结果中只记录一次。扫码流程完成时即使没有识别到二维码，也会返回 `succeeded`，此时 `qr_codes` 为空数组。



只使用相机扫码时，可以在 SSH 终端直接运行：

```bash
python3 /home/achieving/robot_ws/camera/scan_qr.py    # 第 1 列
python3 /home/achieving/robot_ws/camera/scan_qr.py 2  # 第 2 列
```

列号指定本次结果的归档位置。请将待扫列对准画面中央。扫码按二维码中心点过滤，只记录横向位于画面宽度 28%–72% 的码，上下保留完整扫描范围。可在 `camera/scan_qr.py` 顶部调整 `HORIZONTAL_EDGE_MARGIN`，它表示每一侧排除的画面宽度比例。收到首个有效视频帧后，程序只清空指定列，其他列的结果保留。仅输出格式为 `序号:8位数字` 的码值。识别结果在当前列内去重并实时写入 `/home/achieving/robot_ws/camera/qr_codes.json`。按 `Ctrl+C` 退出时，当前列按码值冒号前的数字索引升序保存。原来的无列号 JSON 数组归入第 1 列。

```json
{
  "columns": {
    "1": ["1:93655284", "2:40512443"],
    "2": ["1:12345678"]
  }
}
```

## A2W 左侧机柜全流程巡检

全流程默认依次扫描两列。需要单扫时可传入 `1` 或 `2`，只去对应点位并更新该列。比如：

```bash
./src/run_scan_left_qr.sh 2           # 单独运行左侧扫描
./src/run_inspection.sh               # 全流程双列，使用已有建图
./src/run_inspection_with_mapping.sh   # 全流程双列，启动新建图
./src/run_inspection.sh 2             # 全流程只扫第 2 列
```

每次扫码只更新 `camera/qr_codes.json` 中该点对应的归档列。独立扫描入口需要先把机器狗放到对应列的位置。

在 Orin 的交互式 SSH 终端进入 `/home/achieving/robot_ws/robot_control`，将机身放在地图原点附近并朝地图 +X。

- 已提前运行 `./src/slam_position_demo/run.sh` 并发布 `/robot/slam_pose` 时，运行 `./src/run_inspection.sh`。巡检直接使用现有位姿，结束时保留外部建图会话。
- 由巡检管理建图时，运行 `./src/run_inspection_with_mapping.sh`。巡检在伸缩杆和云台回零后启动 `./src/slam_position_demo/run.sh`，该脚本会结束上一轮建图并开启新会话。新建图会在后台持续运行，日志在 `build/slam_position.log`。

两个入口都会自行启动伸缩杆和云台。巡检先沿用 A → B → C → D 的上下坡流程，到 D 停稳后转向并前往 E `(4.941, -3.855)`。E 点平地巡航速度为 `0.5 m/s`，到点前按现有平地参数减速。在 E 对齐地图 yaw `180°` 并停稳，传 `1` 执行左侧扫描。成功后前往第二列 `(4.401, -3.742)`，同样对齐 yaw `180°`、停稳，再传 `2` 扫描。完成所选的扫描后，依次经过 `(1.988, -1.589)` 和 `(0, -1.589)`，最后回到原点、对齐 yaw `0°` 并趴下。返程平地巡航上限同样为 `0.5 m/s`。

整个流程保持巡检终端有焦点。空格发送 `Damp()` 并结束，Esc 发送 `StopMove()` 并结束。位姿失效、指令报错或扫码失败时也会停止流程。巡检起步前一直等待有效 SLAM 位姿。运行中位姿过期会让底盘停车，建图继续运行。巡检退出时会关闭它启动的伸缩杆、云台和扫码进程，保留 SLAM。

巡检转向参数集中在 `src/waypoint_route_demo/a2_waypoint_route.cpp` 顶部。`MinYawSpeedRadS` 和 `MaxYawSpeedRadS` 默认分别为 `0.40` 和 `1.00 rad/s`。`YawToleranceDeg` 默认 `10°`，容差内不发转向速度。`TurnInPlaceThresholdDeg` 默认 `20°`，行驶中超过该角度时先原地对准，停稳且进入容差后再前进。

修改 C++ 后可重新构建：

```bash
source /opt/ros/humble/setup.bash
cmake -S . -B build
cmake --build build --target a2_waypoint_route -j2
```
