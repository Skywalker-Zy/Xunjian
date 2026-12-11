# JC CAN 云台控制库（Python，无 ROS）

目标设备路径：`/home/achieving/robot_ws/gimbal/lib`。
运行环境：Linux SocketCAN、Python 3.10+，仅使用标准库，不需要 pip 安装。
协议依据：用户提供的《JC系列CAN通信说明》V2.4。未实现力矩控制。

## 中文菜单（推荐）

在设备上运行：

```bash
cd /home/achieving/robot_ws/gimbal/lib
python3 test_menu.py
```

直接输入数字选择查看状态、yaw、pitch、回零、离线测试或参数设置。
首次使用选择 6 填写实际电机参数；菜单不会自动启动 can0，CAN 配置见下文。
运动时提示输入角度和速度，首次运动确认后初始化两轴，后续操作复用连接。
退出不会释放电机或停止已发出的运动；通信/到位失败后需排障并重新启动程序。
原命令行入口不带参数时也会打开菜单：`python3 scripts/test_hardware.py`。

## 文件

- `gimbal_driver/protocol.py`：JC 报文编解码、大端/有符号/单位换算。
- `gimbal_driver/transport.py`：原生 SocketCAN 标准帧收发、过滤、互斥锁和超时。
- `gimbal_driver/motor.py`：单电机读状态、位置模式、PV、闭环与空闲。
- `gimbal_driver/gimbal.py`：yaw/pitch 坐标映射、软限位、回零和到位等待。
- `scripts/test_hardware.py`：只读检查、位置记录、显式运动测试。
- `tests/`：无硬件离线测试，可直接在目标设备运行。

## 首次配置

`config.example.json` **仅是示例，不是已确认的机械参数**。
示例 ID yaw=1/pitch=2、正方向、直驱传动比、零偏 0、角度范围和速度均需核对。
不要根据示例 ID 猜测哪个电机属于哪个轴。

```bash
cd /home/achieving/robot_ws/gimbal/lib
cp config.example.json config.json
nano config.json
```

参数说明：

| 参数 | 含义 |
| --- | --- |
| channel | SocketCAN 接口，设备检查发现 can0 |
| timeout_s | 单次收发超时，默认 0.3 秒 |
| motor_id | 实际电机 CAN ID，1..127，两轴必须不同。本机配置为 yaw=1、pitch=2 |
| direction | +1 / -1，逻辑正向与电机正向的关系 |
| gear_ratio | 电机转角÷云台转角；直驱为 1 |
| zero_offset_deg | 云台逻辑 0° 对应的驱动器角度 |
| min_deg / max_deg | 云台逻辑角度范围；必须包含 0° |
| speed_rpm | 默认电机速度，整数 rpm |
| max_speed_rpm | 允许请求的最大电机速度，整数 rpm |

映射公式：`电机角度 = zero_offset_deg + direction * gear_ratio * 云台角度`。
`speed_rpm` 是电机端速度；云台角速度约为 `rpm * 6 / gear_ratio` 度/秒。
软件范围校验只约束目标，不控制驱动器内部超调，也不构成硬件限位。

## CAN 接口

本次检查时 `can0` 存在但为 DOWN/STOPPED，尚未设置波特率。
库不会自动调用 sudo、修改网卡或启动电机。确认驱动器的实际波特率后由操作者配置。
以下命令适用于驱动器仍使用手册默认 1 Mbps 的情况：

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
ip -details -statistics link show can0
```

如果驱动器波特率被修改，请相应调整。物理接线、终端电阻按实际总线检查。

## 测试脚本

### 1. 离线测试（不打开 CAN，不发送运动指令）

```bash
cd /home/achieving/robot_ws/gimbal/lib
python3 -m unittest discover -s tests -v
```

覆盖手册正负数向量、PV 速度单位、24 位反馈符号扩展、角度坐标转换、限位、
闭环初始化、故障阻断、到位等待、SocketCAN 帧结构/过滤/超时且不重试。
SocketCAN 层使用模拟 socket；这些测试通过不代表物理总线已经连通。

### 2. 只读硬件检查，并记录位置

```bash
python3 scripts/test_hardware.py --config config.json read
python3 scripts/test_hardware.py --config config.json read --save position_snapshot.json
```

读取两轴电机位置、逻辑位置、速度、电压、驱动温度、故障位。
快照用新文件模式写入，不覆盖现有文件；保存失败会报错。
若只连了一轴，脚本会因另一个轴无回复而失败，可用 `JCMotor` 单独读取已知 ID。

### 3. 运动测试（确认配置、电机校准完成、初始空闲状态后运行）

```bash
# 示例为逻辑角度 1°，请根据实际机械条件调整。
python3 scripts/test_hardware.py --config config.json --allow-motion move --yaw 1 --speed-rpm 1
python3 scripts/test_hardware.py --config config.json --allow-motion move --pitch 1 --speed-rpm 1
python3 scripts/test_hardware.py --config config.json --allow-motion move --yaw 1 --pitch 1 --speed-rpm 1
python3 scripts/test_hardware.py --config config.json --allow-motion home --speed-rpm 1 --timeout 30
```

运动脚本先检查目标，再读取两轴故障和当前位置、设置位置梯形轨迹、
预置当前位置目标、进入闭环、发送目标，最后等待到位。
即使只移动一轴，初始化也会使能两轴，使另一轴保持初始化位置。
每次运动脚本要求最初处于空闲；一次脚本结束会继续保持闭环，后续连续控制宜使用下面的长连接接口。
库不自动校准，也不把 `--allow-motion` 当作实际硬件已校准的检测结果。

## Python 控制接口

将本目录加入 `PYTHONPATH`，或从本目录启动 Python：

```python
from gimbal_driver import Gimbal

with Gimbal.from_config('config.json') as gimbal:
    print(gimbal.positions())             # 只读，可由调用方记录
    gimbal.enable()                      # 显式初始化并进入闭环
    gimbal.set_yaw(10.0, wait=True)       # 逻辑 yaw 绝对角度
    gimbal.set_pitch(-5.0, wait=True)     # 逻辑 pitch 绝对角度
    gimbal.move(yaw=0, pitch=5, speed_rpm=2, wait=True)
    gimbal.home(wait=True, timeout_s=30) # 两轴回到配置的逻辑零位
    # gimbal.reset(...) 与 home(...) 完全相同
    # gimbal.idle() 是主动释放两轴，可能失去重力支撑，需调用者决定
```

`wait=False`（默认）只确认写反馈，不能证明到位。
`wait=True` 轮询完整 32 位位置、速度和故障，两次连续满足容差后返回。
默认角度容差 0.3°、电机速度容差 0.5rpm；可直接调用 `wait_until_reached()` 自定义。
到位超时不是停机，Ctrl+C 或关闭 socket 也不会停止已发出的运动。

单电机只读示例：

```python
from gimbal_driver import SocketCanTransport, JCMotor

with SocketCanTransport('can0', [1]) as bus:
    motor = JCMotor(bus, 1)  # 使用真实已知 ID
    print(motor.position())
    print(motor.status())
```

## 回零、绝对位置及通信约束

- `home/reset` 是回到配置零位，不修改驱动器原点，不擦除参数，不重启。
- 位置基于驱动器原点，手册没有保证跨断电保存多圈坐标；重启后回放位置前需验证坐标一致性。
- 使用 PV 命令 0x24，位置×100、速度为整数 rpm；未使用有歧义的力矩寄存器。
- 写反馈 0x2A 的位置只有 24 位；完整位置通过 0x0008 的 32 位值读取。
- 一个总线实例供两轴共用；其他进程不得同时控制同一电机。JC 写反馈不含事务序号或寄存器，无法严格识别并发/迟到 ACK。
- 超时后会话标记为失步，不自动重试，需先排障再重建连接。命令可能已执行。
- 双轴顺序发包，不是同步起动；如果第二轴失败，第一轴可能已运动。
- `enable()` 需要初始空闲；库无法从本手册中的状态寄存器判断闭环状态，不能保证模式切换对已运行设备无运动影响。
- `close()` / 上下文退出仅关闭连接，不释放电机；`idle()` 才会主动释放。

## 本次验证范围

已在目标设备运行离线单元测试与编译检查。未开启 can0，未执行校准、闭环、运动或参数保存。
实际轴 ID、方向、机械零位、行程和波特率需要与硬件核对后再进行只读/运动测试。
