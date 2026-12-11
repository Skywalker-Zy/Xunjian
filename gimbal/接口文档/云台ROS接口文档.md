# 顶部云台 ROS 2 接口

> 角度限幅适用于当前设备。新版的使能、回零和保持指令仍待部署，当前设备上的使能和回零方式见文末。

| 话题 | 类型 | 作用 |
|---|---|---|
| `/robot/cameras/top/enable` | `std_msgs/msg/String` | 输入，JSON 的 `enabled: true` 使能两轴，`enabled: false` 失能两轴 |
| `/robot/cameras/top/set_angles` | `std_msgs/msg/String` | 输入，JSON 设置 yaw、pitch 的绝对角度（度），或请求保持当前位置 |
| `/robot/cameras/top/home` | `std_msgs/msg/String` | 输入，JSON 命令两轴回到配置零点 |
| `/robot/cameras/top/angles` | `std_msgs/msg/String` | 输出，同一条 JSON 消息反馈两轴当前角度，例如 `{"yaw":10.0,"pitch":-5.0}` |
| `/robot/cameras/top/task_status` | `std_msgs/msg/String` | 输出，JSON 对象反馈任务执行状态 |

## 指令与请求编号

三个输入话题都在 `String.data` 中接收 JSON 对象。原有 `enable`（`Bool`）和 `home`（`Empty`）发布端需改用 `String`。

| 动作 | 话题 | JSON 示例 |
|---|---|---|
| 使能 | `enable` | `{"enabled":true,"request_id":"enable-1"}` |
| 失能 | `enable` | `{"enabled":false,"request_id":"disable-1"}` |
| 设置角度 | `set_angles` | `{"yaw":5.0,"pitch":-5.0,"request_id":"move-1"}` |
| 保持当前位置 | `set_angles` | `{"hold":["yaw"],"request_id":"hold-1"}` |
| 回零 | `home` | `{"request_id":"home-1"}` |

`request_id` 可省略或传 `null`。需要跟踪结果时，为每条指令分配唯一的非空字符串，先订阅 `task_status`，再按对应的 `request_id` 匹配结果。节点生成的 `task_id` 在同一个任务的各条反馈中相同。启动自动回零的 `kind` 为 `startup_home`，`request_id` 为 `null`。

`enable` 必须提供 JSON 布尔值 `enabled`。`home` 只接收可选的 `request_id`，无需关联时发送 `{}`。手动使能保持当前位置，手动回零通过 `home` 触发。

一条 `set_angles` 可以同时提交 yaw 和 pitch。两轴一起校验，随后在同一次驱动调用内按顺序发送各自的 CAN 帧。缺省或填写 `null` 的轴保留原目标。两个轴都为空时，指令会被拒绝。

## 修改角度限位

在 Jetson 上编辑 `/home/achieving/robot_ws/gimbal/lib/config.json`，修改对应轴下的 `min_deg` 和 `max_deg`，单位为度。区间必须包含 0°。重启云台节点后加载修改。当前配置为 yaw `-120～120`、pitch `-60～60`。

每个有效的数字目标会独立限幅。例如 `{"yaw":130,"pitch":10}` 实际执行 yaw 120°、pitch 10°。状态中的 `requested_targets` 是原始目标，`targets` 是限幅后的执行目标，`clamped_axes` 列出被限幅的轴。到位也按 `targets` 判断。

发送 `{"hold":["yaw"],"request_id":"hold-1"}` 可将 yaw 的当前位置设为保持目标。要同时保持两轴，发送 `{"hold":["yaw","pitch"]}`。保持指令要求云台已使能，可以在当前位置超出运动软限位时使用。驱动会先读取实际角度，再以不超过 5 rpm 的轨迹速度发送保持目标。

## 状态反馈

`task_status` 保留 `task_id`、`request_id`、`kind`、`state`、`targets`、`enabled` 和 `message`，并增加 `tracking`、`reason` 和 `axes`。`task_id` 由节点生成，`request_id` 供调用方关联消息。`kind` 包括 `startup_home`、`set_angles`、`home`、`hold`、`enable`、`disable`、`motion` 和 `feedback`。

| 状态 | 含义 |
|---|---|
| `running` | 已向驱动器发送位置目标，等待到位 |
| `succeeded` | 目标轴全部到位，或使能、失能已完成 |
| `rejected` | 指令格式错误、云台未使能、启动回零中或已有故障 |
| `failed` | 通信、驱动器故障或到位超时，原因在 `message` |
| `cancelled` | 新的角度或保持目标已下发，旧任务停止跟踪，或云台已失能 |
| `observed` | `kind: motion`，轴的速度观测有变化，可在任务结束后继续收到 |

对接时等待同一个 `request_id` 的终态 `succeeded`、`rejected`、`failed` 或 `cancelled`。有效编号会原样回传，即使指令因未使能或字段错误被拒绝。使能、失能直接返回终态，回零与运动任务在发送目标后先报告 `running`。

- `tracking: false` 表示这条状态对应的任务当前未被跟踪。典型结束原因是 `superseded`（被取代）、`timeout`（超时）、`disabled`（失能）和 `fault`（故障）。超时保留驱动器已接收的目标。
- `axes.yaw` 和 `axes.pitch` 各含 `command`、`command_task_id`、`motion`。其中 `command` 表示最近确认的控制指令，取值为 `position`、`hold`、`released` 或 `unknown`。未被新指令指定的轴会保留其原指令和任务编号。
- `motion` 表示速度观测，取值为 `moving`、`stopped` 或 `unknown`。连续两次电机转速绝对值 **≤ 0.5 rpm** 才记为 `stopped`。刚发完新指令或发生通信故障时，相关状态为 `unknown`。仅当 `command: hold`、`motion: stopped` 且对应保持任务为 `succeeded`，才能确认该保持任务已经完成。

到位和保持任务只检查本次指定的轴。默认连续两次采样满足角度误差 **≤ 2°** 和低速条件后报成功。`arrival_tolerance_deg` 可调整角度容差，`motion_timeout_s` 默认 15 秒。上层如果要求两轴都停稳，应检查两轴最新的 `motion` 都为 `stopped`。

反馈话题使用 Reliable 和 Transient Local。角度保留最近一条，任务状态保留最近十条。

## 真机启动与测试

终端 A 启动驱动。脚本会检查 `can0`，需要时通过 `sudo` 将接口配置为 **1 Mbps** 并启用。节点读取 `lib/config.json` 后，**自动使能，然后回到 yaw=0°、pitch=0°**。启动回零任务在状态话题上显示为 `startup_home`。

```bash
cd /home/achieving/robot_ws/gimbal
bash run_camera_gimbal_ros2.sh
```

终端 B 观察任务状态。将 `task_status` 换成 `angles` 即可查看角度。

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /robot/cameras/top/task_status --qos-durability transient_local
```

启动回零成功后，在另一个终端逐条测试双轴、单轴和手动回零。

```bash
source /opt/ros/humble/setup.bash
ros2 topic pub --once /robot/cameras/top/set_angles std_msgs/msg/String 'data: "{\"yaw\": 5.0, \"pitch\": -5.0, \"request_id\": \"both-1\"}"'
ros2 topic pub --once /robot/cameras/top/set_angles std_msgs/msg/String 'data: "{\"yaw\": 15.0, \"pitch\": null, \"request_id\": \"yaw-1\"}"'
ros2 topic pub --once /robot/cameras/top/home std_msgs/msg/String 'data: "{\"request_id\": \"home-1\"}"'
```

如需失能或重新使能，向 `enable` 发布对应的 JSON 指令。

```bash
ros2 topic pub --once /robot/cameras/top/enable std_msgs/msg/String 'data: "{\"enabled\": false, \"request_id\": \"disable-1\"}"'
ros2 topic pub --once /robot/cameras/top/enable std_msgs/msg/String 'data: "{\"enabled\": true, \"request_id\": \"enable-1\"}"'
```

## 当前设备的使能和回零

当前部署版本使用 `Bool` 使能和失能，使用 `Empty` 回零。当前版本的 `set_angles` 已支持 `request_id`，使能和回零的请求编号以及保持指令随新版驱动生效。

```bash
source /opt/ros/humble/setup.bash
ros2 topic pub --once /robot/cameras/top/enable std_msgs/msg/Bool '{data: true}'
ros2 topic pub --once /robot/cameras/top/home std_msgs/msg/Empty '{}'
ros2 topic pub --once /robot/cameras/top/enable std_msgs/msg/Bool '{data: false}'
```
