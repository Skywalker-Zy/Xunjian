# Xunjian — 机房机柜巡检实机工作空间

基于 **Jetson Orin NX** 的机房/机柜二维码巡检实机代码仓库，运行于 **ROS 2 Humble**（内部外设协调）与 **Unitree SDK2 / DDS**（宇树 A2W 本体通信）环境。

项目核心扫描模组为 **「山社 57C 伸缩杆 + JC 双轴 CAN 云台 + 4K USB 相机」**，载体方案经历了从机器狗到小推车的演进（底层伸缩杆、云台、相机与单列扫码流程完全复用）：

1. **前期版本（机器狗版，`robot_control/`）**：最初基于宇树 A2 / A2W 轮足机器狗开发，已完成依据 SLAM 位姿按路点自主过坡、双列扫拍并返航趴下的完整闭环（代码保留在仓库中供后续参考）。
2. **当前版本（小推车版·实际交付，`touch_ui/`）**：后期因需求调整改为 4040 铝材小推车 + 夹桌防摇支架方案，通过 7 寸 `1024×600` 电容触摸屏一键完成实时对齐预览、自动高低位扫拍、结果实时刷新、历史归档与防烧屏屏保（已配置开机自动登录、永不息屏与全屏自启）。

---

## 文档导航（推荐阅读顺序）

| 文档 | 内容说明 |
| --- | --- |
| **[快速上手指南](docs/01_快速上手指南.md)** | 新人 10 分钟上手：SSH 连接、推车 7 寸屏日常操作、SSH 远程启停/VNC、单模块调试、A2W 巡检与常见故障速查 |
| **[全系统接口手册](docs/02_全系统接口手册.md)** | 统一接口参考：通信架构图、硬件设备映射、ROS 2 全部话题与 JSON 协议、Unitree DDS 接口、数据文件格式与脚本入口 |
| **[二次开发与维护指南](docs/03_二次开发与维护指南.md)** | 高频参数修改位置（推车高度/扫码范围/云台限位/路点）、C++ 编译、无硬件测试、新机部署清单与避坑要点 |
| 各模块细分文档 | [touch_ui/README.md](touch_ui/README.md) · [robot_control/README.md](robot_control/README.md) · [lift 接口文档](lift/接口文档/伸缩杆ros2接口.md) · [gimbal 接口文档](gimbal/接口文档/云台ROS接口文档.md) · [42lift 文档](42lift/接口文档/42lift驱动使用与测试.md) |

---

## 目录结构

```text
robot_ws/
├── docs/               # 仓库级统一文档（快速上手、全系统接口手册、二次开发与维护指南）
├── touch_ui/           # 推车 7 寸触摸屏 PyQt5 全屏交互终端（实时预览、扫描控制、历史、防烧屏屏保）
├── robot_control/      # A2W 主控、SLAM 位姿桥接、路点导航、自动巡检总调度与单列扫码编排（C++ / Python）
├── camera/             # 顶部相机无界面 4K 抓图与二维码识别（GStreamer + OpenCV + zxingcpp）
├── gimbal/             # 顶部两轴云台 SocketCAN 驱动与 ROS 2 控制节点
├── lift/               # 顶部伸缩杆 RS485/ModbusRTU 驱动与 ROS 2 节点（当前巡检默认使用）
├── 42lift/             # 备用伸缩杆驱动（ZDT_X42S 闭环步进电机串口驱动与 ROS 2 节点）
├── a2_sdk_build/       # 宇树 unitree_sdk2 中 A2 官方示例的独立 CMake 构建封装
└── .gitignore          # 忽略宇树官方依赖仓库、构建产物及运行时数据
```

---

## 各组件介绍

### 1. `touch_ui/` — 推车 7 寸触摸屏交互终端（主用）
面向 **7 寸 `1024×600` HDMI + USB 电容触摸屏**的 PyQt5 全屏交互程序，直接复用 `lift/`、`gimbal/`、`camera/` 及 `robot_control/src/run_scan_left_qr.sh`，详细说明见 [touch_ui/README.md](touch_ui/README.md)。

- **`main.py` / `run_touch_ui.sh`**：程序入口（带 `/tmp/touch_ui.lock` 单实例锁与信号安全退出），SSH 下自动识别本机 X11 显示号（`:1` / `:0`）与 `XAUTHORITY`，支持 `--windowed`、`--dry-run`、`--no-auto-hw` 及 Qt VNC 远程预览。
- **`stop_touch_ui.sh` / `restart_touch_ui.sh`**：SSH 远程一键安全停止与重启脚本，固定执行「清扫码残留 → 云台归中 `0°/0°` 与伸缩杆回零 `1.40 m` → 全部优雅退出」。
- **`autostart_touch_ui.sh`**：开机自启包装脚本（日志输出至 `touch_ui/data/autostart.log`）。
- **`core/`**：双模式相机预览（待机直连 GStreamer / 扫描期读取 `/dev/shm/touch_ui_preview.jpg` 避免占用冲突）、ROS 2 硬件状态监控、扫码子进程实时解析、退出前复位等待与双份本地存储（兼容 `camera/qr_codes.json` 并追加 `touch_ui/data/history.json`）。
- **`ui/`**：`1024×600` 深色高对比度主界面、`28%–72%` 有效对齐参考框、历史查看与二次确认清除弹窗、以及 24/7 防泄漏加固的谷歌小恐龙全色谱防烧屏屏保。

### 2. `robot_control/` — 整机控制与自动巡检核心
Orin NX 通过有线网口 `enP8p1s0` 与 A2W 底层 DDS 通信，集成调试工具、单列扫码编排与自动巡检主流程，详细操作说明见 [robot_control/README.md](robot_control/README.md)。

- **`src/init_lift_gimbal.sh`**：一键启动顶部伸缩杆（`lift/`）和云台（`gimbal/`）ROS 2 节点并自动回零。
- **`src/scan_left_qr.py` / `src/run_scan_left_qr.sh`**：单列左侧机柜扫码编排脚本（推车与 A2W 模式共用），协调伸缩杆高低位升降、云台俯仰扫拍与相机解码，并发布 `/robot/inspection/left_qr/status`。
- **`src/key_control_demo/`**：VS Code 远程终端键盘遥控（`keyboard_control.py` + `a2_keyboard.cpp`），支持前进/横移/转向、站立/趴下及空格急停。
- **`src/status_demo/`**：终端实时状态面板（`a2_status.cpp`），原位刷新运控模式、速度、IMU、SLAM 里程计及双电池电量。
- **`src/slam_position_demo/`**：SLAM 建图与位姿转发节点（`slam_position.cpp`、`run.sh`），管理宇树 `slam_operate` 会话，并将 `rt/unitree/slam_mapping/odom` 转发为 ROS 2 话题 `/robot/slam_pose`。
- **`src/waypoint_route_demo/`**：路点导航与巡检主程序（`a2_waypoint_route.cpp`、`inspection_child.hpp`），订阅 `/robot/slam_pose` 控制底盘走点、降高过坡、急停保护，并拉起外设与扫码流程。
- **`src/run_inspection.sh` / `src/run_inspection_with_mapping.sh`**：A2W 完整自动巡检入口（前者复用已有 SLAM 会话，后者自动托管新建图会话）。

### 3. `camera/` — 顶部相机采图与二维码识别
面向无显示器 SSH 及推车触控环境的相机采集与扫码模块，默认使用 V4L2 设备 `/dev/video0`。

- **`capture_photo.py`**：通过 GStreamer 在无界面终端下抓取 4K 静态图片并保存至 `camera/photos/`（运行时目录，已忽略）。
- **`scan_qr.py`**：多线程抓取视频帧并使用 OpenCV + `zxingcpp` 识别机柜二维码（默认匹配 `数字:8位数字` 格式），去重后写入 `camera/qr_codes.json`；支持通过可选环境变量 `QR_PREVIEW_PATH` 向 `/dev/shm` 原子写入实时预览帧供 `touch_ui` 显示。

### 4. `gimbal/` — 顶部云台驱动与 ROS 2 接口
基于 SocketCAN（`can0`，波特率 `1 Mbps`）驱动 JC 系列云台电机，启动脚本 `run_camera_gimbal_ros2.sh` 会自动检查并拉起 `can0`。详细接口见 [gimbal/接口文档/云台ROS接口文档.md](gimbal/接口文档/云台ROS接口文档.md)。

- **`lib/gimbal_driver/`**：底层 CAN 协议帧封装、电机控制、传输层与单元测试；配置文件位于 `lib/config.json`（默认限位：`yaw ±120°`，`pitch ±55°`）。
- **`ros2_gimbal.py`**：ROS 2 云台控制节点，启动时自动使能两轴并回零，提供 `/robot/cameras/top/{enable,set_angles,home,angles,task_status}` 等接口。
- **`test_ros2.py` / `test_ros2.sh`**：ROS 2 接口联调测试脚本。

### 5. `lift/` — 顶部伸缩杆驱动与 ROS 2 接口（主用）
驱动山社 RS485（ModbusRTU，设备 `/dev/robot_lift`）伸缩杆电机，控制顶部相机光心离地高度（默认光心偏移 `1.400 m`，有效范围 `1.400–1.900 m`），由 `robot_control` 与 `touch_ui` 默认调用。详细接口见 [lift/接口文档/伸缩杆ros2接口.md](lift/接口文档/伸缩杆ros2接口.md)。

- **`lib/lift.py`**：底层 ModbusRTU 串口驱动与回零/定位逻辑。
- **`lift_ros2.py` / `run_lift_ros2.sh`**：ROS 2 伸缩杆控制节点，提供 `/robot/cameras/top/{set_height,height,at_target}` 与 `/robot/command_status` 话题。

### 6. `42lift/` — 步进伸缩杆驱动与 ROS 2 接口（备用/独立方案）
面向张大头 `ZDT_X42S` 第二代闭环步进电机的串口驱动（默认设备 `/dev/42lift`，波特率 `115200`）。详细说明见 [42lift/接口文档/42lift驱动使用与测试.md](42lift/接口文档/42lift驱动使用与测试.md)。

- **`lift_serial.py`**：底层串口协议与命令行测试工具（支持读位置、查状态、使能、相对运动等）。
- **`lift_ros2.py` / `run_lift_ros2.sh`**：对应的 ROS 2 控制节点与启动脚本（话题位于 `/robot/lift42/*`，若切为主用需先与 `lift/` 协议对齐）。

### 7. `a2_sdk_build/` — 宇树 A2 官方示例构建封装
仅包含一份精简的 `CMakeLists.txt`，用于单独编译 `../unitree_sdk2/example/a2` 中的官方示例程序（避开其他机型示例的额外依赖）。

---

## 外部依赖与系统级配置（未纳入本仓库）

### 1. 外部代码仓库（仅 A2W 编译与联调需要）
为保持仓库轻量，`.gitignore` 排除了宇树官方上游仓库与编译产物。实机已验证版本如下：

| 目录名 | 上游仓库 | 实机分支 / Commit |
| --- | --- | --- |
| `unitree_sdk2/` | `https://github.com/unitreerobotics/unitree_sdk2` | `main` (`b7fec60`) — `robot_control` 与 `a2_sdk_build` 直接引用 `../unitree_sdk2` |
| `unitree_ros2/` | `https://github.com/unitreerobotics/unitree_ros2` | `master` (`668d1ec`) |
| `unitree_slam/` | `https://github.com/unitreerobotics/unitree_slam` | `unitree_slam_A2` (`56598cb`) |

### 2. 运行环境与 Python 依赖
- **ROS 2 Humble**（`/opt/ros/humble`）及 `rmw_fastrtps_cpp`
- **Python 依赖**：`rclpy`、`PyQt5`、`opencv-python`、`numpy`、`zxingcpp`、`PyGObject (Gst)`、`pyserial`、`python-can`

### 3. Jetson Orin NX 系统底层配置
- **RS485 伸缩杆固定设备名**：`/etc/udev/rules.d/99-robot-lift.rules` 将 CP210x（`10c4:ea60`）绑定为 `/dev/robot_lift`
- **SocketCAN 开机自启**：`/etc/systemd/system/can0-setup.service` 调用 `/usr/local/sbin/can0-setup` 自动以 `1 Mbps` 拉起 `can0`
- **7 寸屏免密开机自启与永不息屏**：
  - `/etc/gdm3/custom.conf` 启用 `achieving` 自动登录
  - `~/.config/autostart/no-screen-blank.desktop` 关闭 X11 DPMS 与黑屏保护
  - `~/.config/autostart/touch-ui.desktop` 开机全屏拉起 `touch_ui/autostart_touch_ui.sh`

---

## 快速开始

> **SSH 连接说明**：主机名 `jetson-thor`，用户名 `achieving`，密码 `user`，工作目录 `/home/achieving/robot_ws`。局域网 IP 由路由器动态分配会变动，连接前请通过路由器后台或本机 `hostname -I` 获取当前 IP 后执行 `ssh achieving@<Jetson当前IP>`。
> **供电红线**：Jetson Orin NX 严禁直接接入 24V，必须经 24V→12V 降压模块确认输出 12V 后供电！

### 1. 小推车 7 寸触摸屏（当前交付方案，日常最常用）
```bash
# 桌面终端或 SSH 直接启动到 7 寸触摸屏
/home/achieving/robot_ws/touch_ui/run_touch_ui.sh

# SSH 远程安全停止（自动清残留 -> 云台归中 + 伸缩杆回零 -> 全部退出）
/home/achieving/robot_ws/touch_ui/stop_touch_ui.sh

# SSH 远程一键重启到 7 寸触摸屏
/home/achieving/robot_ws/touch_ui/restart_touch_ui.sh
```

### 2. 编译与运行 `robot_control`（A2W 模式或单列调试）
```bash
# 编译 C++ 节点
cd /home/achieving/robot_ws/robot_control
source /opt/ros/humble/setup.bash
cmake -S . -B build
cmake --build build -j2

# 单独初始化顶部伸缩杆与云台（自动回零）
./src/init_lift_gimbal.sh

# 单独执行一列左侧机柜扫码（例如第 1 列）
./src/run_scan_left_qr.sh 1

# 键盘遥控 A2W / 实时状态监控 / 完整自动巡检
python3 src/key_control_demo/keyboard_control.py
./build/a2_status
./src/run_inspection_with_mapping.sh
```

> **安全提示**：
> - 推车模式切勿直接强杀进程导致相机占用或伸缩杆停在高位，请统一使用 `touch_ui/stop_touch_ui.sh`；
> - A2W 实机测试和自动巡检期间请保持终端焦点可用（`Space` 触发 `Damp()` 急停，`Esc` 触发 `StopMove()` 停车），并随时保留实体遥控器接管。
