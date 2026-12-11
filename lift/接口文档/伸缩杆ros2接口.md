# 伸缩杆接口

伸缩杆节点运行在 Orin NX 上，使用 ROS 2 Humble。高度表示顶部相机光心距地高度，单位为米。默认光心偏移为 `1.400 m`，伸缩行程为 `0–0.50 m`，因此有效高度范围是 `1.400–1.900 m`。偏移可在 `lift_ros2.py` 文件开头修改，也可用 `camera_offset_m` 参数覆盖。

定位速度在 `lift_ros2.py` 顶部通过 `POSITION_SPEED_RPM` 修改，默认 1000 rpm。回零速度默认 500 rpm，可用 `homing_speed_rpm` 在驱动器允许的 1–511 rpm 内覆盖。复位范围上界通过 `RESET_THRESHOLD_M` 修改，默认 0.02 m。建立零点后，收到回零指令且当前位置高于阈值时，先以定位速度移到阈值，确认到位后再低速回负限位置零。首次回零和已在阈值以内时直接回负限位。启动参数 `position_speed_rpm` 和 `reset_threshold_m` 可覆盖这两个默认值。

## ROS 2 话题

| 话题 | 方向 | 消息类型 | 用途 |
| --- | --- | --- | --- |
| `/robot/cameras/top/set_height` | 输入 | `std_msgs/msg/String` | JSON 高度指令，包含 `request_id` 和 `height_m`。有限数值超出范围时先限幅。限幅后目标伸出量小于或等于 `2 cm` 时回负限位并置零，否则执行绝对定位。 |
| `/robot/cameras/top/height` | 输出 | `std_msgs/msg/Float64` | 反馈实际光心高度，单位为米，发布前四舍五入到小数点后三位。 |
| `/robot/cameras/top/at_target` | 输出 | `std_msgs/msg/String` | JSON 到位反馈，包含 `request_id`、`state`、`at_target` 和 `reason`。 |
| `/robot/command_status` | 输出 | `std_msgs/msg/String` | JSON 命令处理结果，包含 `topic`、`request_id`、`accepted`、`reason` 和 `stamp`。 |

## 高度指令

```json
{"request_id":"lift-001","height_m":1.450}
```

上层为每条指令生成唯一的非空字符串 `request_id`，例如 UUID。同一个高度再次下发时也要使用新 ID。`height_m` 填 JSON 数值，按默认偏移，`1.450` 对应伸出 `5 cm`，`1.400` 对应回零。`set_height` 的发布端和 `at_target` 的订阅端都使用 `std_msgs/msg/String`。

## /robot/cameras/top/at_target 时序说明

先订阅反馈，再发布高度指令，按 `request_id` 匹配结果。节点按接收顺序逐条执行已通过校验的指令。

| `state` | `at_target` | 何时发布 |
| --- | --- | --- |
| `pending` | `false` | 指令通过校验，正在排队或等待执行完成。 |
| `succeeded` | `true` | 真机读取到本次指令的驱动器到位标志 `X12=1`。回零指令先完成回零并验证零点，再读取 `X12`。 |
| `failed` | `false` | 指令被拒绝、执行出错或等待到位超时。`reason` 说明原因，有效 ID 原样返回。 |

```jsonl
{"request_id":"lift-001","state":"pending","at_target":false,"reason":"等待执行及到位"}
{"request_id":"lift-001","state":"succeeded","at_target":true,"reason":"驱动器报告到位"}
```

上层收到**同一 ID** 的 `succeeded` 后即可推进后续动作，收到 `failed` 时按 `reason` 处理。若要在该高度拍照，拍完后再下发下一条目标。启动时的自动回零使用 `request_id: null`。没有有效 ID 的指令通过 `command_status` 返回 `accepted=false` 和 `request_id: null`。

`command_status` 的 `accepted=true` 表示位置指令已下发，或回零并置零已完成。到位以 `at_target` 的最终结果为准。驱动器的到位信号来自状态寄存器 `0x0006` 的 bit 12。等待该信号的超时由 `arrival_timeout_s` 设置，默认 `30 s`，从指令下发或回零完成后开始计时。上层等待时间还需计入排队和回零时间。`at_target` 和 `command_status` 会实时发布事件，订阅者应在发指令前接入。

## 启动与测试

在终端 A 启动节点。真机模式默认启动时回负限位，开始前确认伸缩杆的运动路径畅通。可以在启动命令后加 `--ros-args -p dry_run:=true` 模拟验证消息收发。

```bash
cd /home/achieving/robot_ws/lift
bash run_lift_ros2.sh
```

在终端 B 先订阅到位结果。

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /robot/cameras/top/at_target
```

在终端 C 发指令。真机模式下先等待终端 A 输出回零完成。每次重做测试时更换示例 ID。

```bash
source /opt/ros/humble/setup.bash

# 伸出 5 cm
ros2 topic pub --once /robot/cameras/top/set_height std_msgs/msg/String 'data: "{\"request_id\":\"lift-001\",\"height_m\":1.450}"'

# 收到 lift-001 的 succeeded 后读取高度，预期 1.450 m
ros2 topic echo /robot/cameras/top/height --once

# 回零，等待 lift-002 的 succeeded
ros2 topic pub --once /robot/cameras/top/set_height std_msgs/msg/String 'data: "{\"request_id\":\"lift-002\",\"height_m\":1.400}"'
```

需要观察命令处理结果时，在发指令前另开终端订阅。

```bash
ros2 topic echo /robot/command_status
```
