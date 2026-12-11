# 42lift 驱动使用与测试

适用于 ZDT X42S Emm 固件。驱动文件是 `lift_serial.py`，默认串口 `/dev/42lift`，波特率 `115200`，地址 `1`。USB 转 TTL 转换器使用已固定的物理 USB 口。

## 连通和使能

```bash
cd /home/achieving/robot_ws/42lift
ls -l /dev/42lift
python3 lift_serial.py read
python3 lift_serial.py status
python3 lift_serial.py enable
```

`read` 输出带符号的整数脉冲数，单位与 `move-pulses` 一致。查看电机轴角度用 `python3 lift_serial.py read --degrees`。`status` 中的 `enabled`、`at_target`、`stalled`、`stall_protection` 分别表示使能、到位、实时堵转和堵转保护。

## 短程运动测试

确认伸出方向有行程余量后逐条执行。每次位置运动停稳后，用 `read` 核对实际角度。`Position command accepted` 表示电机已受理命令。

```bash
# 相对当前位置伸出 9°，停稳后读数应比起始值小约 80 脉冲
python3 lift_serial.py move -9 --rpm 5 --accel 80
python3 lift_serial.py read

# 相对当前位置缩回 80 脉冲，停稳后读数应增加约 80 脉冲
python3 lift_serial.py move-pulses 80 --rpm 5 --accel 80
python3 lift_serial.py read

# 已建立且确认零点可达时，测试绝对位置
python3 lift_serial.py move-pulses 0 --absolute --rpm 5 --accel 80
python3 lift_serial.py read

# 短时伸出，随后自动发送停止
python3 lift_serial.py speed -5 --seconds 0.5 --accel 80
python3 lift_serial.py read
```

相对模式下，负值是 CCW 伸出，正值是 CW 缩回。`move` 和 `move-pulses` 加 `--absolute` 后，输入是相对驱动器零点的目标坐标。当前设置为 **3200 命令脉冲/电机转**，80 脉冲等于 9°。`--rpm` 是电机转速，`--accel` 是 Emm 的 0–255 加速度档位。速度测试中按 `Ctrl+C` 会尝试停止，也可在串口空闲时单独运行 `python3 lift_serial.py stop`。

## 回零和堵转

- `python3 lift_serial.py home-settings` 查看驱动器内的默认回零模式、方向和速度。
- `python3 lift_serial.py home --coordinate-zero` 返回已有坐标零点。直接运行 `python3 lift_serial.py home` 会触发驱动器当前配置的默认回零。此前读到的配置为 CW、400 RPM 碰撞回零，执行前先核对当前配置和机械条件。
- 排除卡滞后，运行 `python3 lift_serial.py clear-stall` 解除保护，再用 `status` 复查。该命令是驱动器共用的保护复位指令。

## Python 调用

```python
from lift_serial import LiftSerial

with LiftSerial() as lift:
    print(lift.read_position_pulses())
    print(lift.read_position())  # 单位是度
    print(lift.is_stalled())
    # 需要运动时先 lift.enable()，再调用 move() 或 move_pulses()。
    # lift.move_pulses(-80, rpm=5, acceleration=80) 是相对伸出。
```

## ROS 2 高度控制

在 Jetson 的一个终端启动节点。节点启动后会使能并按驱动器默认设置自动回零一次，回零成功后才接受位置指令。串口由节点独占，使用 ROS 2 测试时退出直接打开串口的脚本。

```bash
cd /home/achieving/robot_ws/42lift
./run_lift_ros2.sh
```

只读检查可用 `./run_lift_ros2.sh --ros-args -p auto_home_on_start:=false` 关闭启动回零。

话题前缀为 `/robot/lift42/`。

| 话题（相对于前缀） | 消息类型 | 用法 |
| --- | --- | --- |
| `home` | `std_msgs/msg/Empty` | 使用驱动器已配置的默认模式回零，成功后开放运动指令 |
| `set_pulses` | `std_msgs/msg/Int64` | 输入驱动器绝对脉冲坐标，截断到 `[-430000, -10000]` 再发送 |
| `set_height` | `std_msgs/msg/Float64` | 输入米，截断到 `[0, 0.60]` 后线性换算为绝对脉冲 |
| `set_speed` | `std_msgs/msg/Float64` | 设置后续位置指令的 RPM，默认 400 |
| `pulses` | `std_msgs/msg/Int64` | 实时回读的带符号脉冲 |
| `height` | `std_msgs/msg/Float64` | 回零成功后的实时高度，单位米 |
| `status` | `std_msgs/msg/String` | 回零、到位、限幅、堵转重试和错误信息 |

`set_height` 和 `height` 的单位都是米（m）。`set_pulses` 和 `pulses` 使用驱动器的绝对脉冲坐标，原始脉冲直接发送。

| 高度 | 绝对脉冲 |
| --- | ---: |
| 0 m | -10000 |
| 约 -0.01429 m | 0（驱动器零点） |
| 0.30 m | -220000 |
| 0.60 m | -430000 |

每升高 0.01 m，目标减少 7000 脉冲。反馈按实际脉冲线性换算，因此回零后可显示负高度。位置指令才执行限幅，例如下发 0 脉冲会被限制到 -10000 脉冲。目标脉冲小于当前位置时是 CCW 伸出，目标脉冲大于当前位置时是 CW 缩回。终端日志使用中文，`status` 保留原有事件标识。

运动中检测到堵转时，节点停止并尝试解除保护，最多两次重发原位置目标。若仍堵转，节点会记录结果，解除保护后自动回零一次，再重发原位置目标一次。如果再次堵转，节点放弃该目标。运动或回零期间的新位置指令会被拒绝。节点默认给回零 45 秒，驱动器的回零参数仍由驱动器自身配置。

### ROS 2 测试命令

启动前先确认驱动器默认回零配置及方向。目前记录的默认设置是 CW、400 RPM 碰撞回零。等终端显示「回零完成」后，在第二个终端逐条执行以下命令。发送位置指令后等终端显示「已到位」，再执行下一条。

```bash
source /opt/ros/humble/setup.bash
ros2 topic pub --once /robot/lift42/set_speed std_msgs/msg/Float64 '{data: 10.0}'
ros2 topic pub --once /robot/lift42/set_pulses std_msgs/msg/Int64 '{data: -10000}'
ros2 topic echo --once /robot/lift42/pulses
ros2 topic echo --once /robot/lift42/height
ros2 topic pub --once /robot/lift42/set_height std_msgs/msg/Float64 '{data: 0.001}'
ros2 topic pub --once /robot/lift42/set_pulses std_msgs/msg/Int64 '{data: -10000}'
```

需要手动重新回零时，执行 `ros2 topic pub --once /robot/lift42/home std_msgs/msg/Empty '{}'`。可在单独的终端运行 `ros2 topic echo /robot/lift42/status` 观察恢复过程。堵转恢复可用虚拟串口检查，实机短程联调无需故意顶住行程端点。
