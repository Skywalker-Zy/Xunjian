# Xunjian — 宇树 A2W 实机巡检工作空间

基于 **宇树 A2 / A2W 机器狗 + Jetson Orin NX** 的机房/机柜自动巡检实机代码仓库，运行于 **ROS 2 Humble** 与 **Unitree SDK2 (DDS)** 环境。

核心巡检流程：机器狗依据 SLAM 实时位姿按路点自主行进至目标机柜列 → 自动控制顶部**伸缩杆 + 云台 + 相机**完成低位与高位俯仰扫描 → 识别机柜二维码并归档输出 → 自动返航回原点并趴下。

---

## 目录结构

```text
robot_ws/
├── robot_control/      # 主控、SLAM 位姿桥接、路点导航与自动巡检总调度（C++ / Python）
├── camera/             # 顶部相机无界面 4K 抓图与二维码识别（GStreamer + OpenCV + zxingcpp）
├── gimbal/             # 顶部两轴云台 CAN 驱动与 ROS 2 控制节点
├── lift/               # 顶部伸缩杆 RS485/ModbusRTU 驱动与 ROS 2 节点（当前巡检默认使用）
├── 42lift/             # 另一套伸缩杆驱动（ZDT_X42S 闭环步进电机）与 ROS 2 节点
├── a2_sdk_build/       # 宇树 unitree_sdk2 中 A2 官方示例的独立 CMake 构建封装
└── .gitignore          # 忽略宇树官方依赖仓库、构建产物及运行时文件
```

---

## 各组件介绍

### 1. `robot_control/` — 整机控制与自动巡检核心
Orin NX 通过有线网口 `enP8p1s0` 与 A2W 底层 DDS 通信，集成调试工具与自动巡检主流程，详细操作说明见 [robot_control/README.md](robot_control/README.md)。

- **`src/key_control_demo/`**：VS Code 远程终端键盘遥控（`keyboard_control.py` + `a2_keyboard.cpp`），支持前进/横移/转向、站立/趴下及空格急停。
- **`src/status_demo/`**：终端实时状态面板（`a2_status.cpp`），订阅 DDS 状态话题，原位刷新运控模式、速度、IMU 姿态、SLAM 里程计坐标及双电池电量。
- **`src/slam_position_demo/`**：SLAM 建图与位姿转发节点（`slam_position.cpp`、`run.sh`），管理宇树 `slam_operate` 建图会话，并将 `rt/unitree/slam_mapping/odom` 转发为 ROS 2 话题 `/robot/slam_pose`（`geometry_msgs/msg/PoseStamped`）。
- **`src/waypoint_route_demo/`**：路点导航与巡检主程序（`a2_waypoint_route.cpp`、`inspection_child.hpp`），订阅 `/robot/slam_pose` 控制底盘走点、转向对准与安全限速/急停，并拉起伸缩杆、云台与扫码流程。
- **`src/init_lift_gimbal.sh`**：一键启动顶部伸缩杆（`lift/`）和云台（`gimbal/`）ROS 2 节点并自动回零。
- **`src/scan_left_qr.py` / `src/run_scan_left_qr.sh`**：单列左侧机柜扫码测试脚本，协调伸缩杆升降、云台俯仰扫描与相机解码，并将状态发布至 `/robot/inspection/left_qr/status`。
- **`src/run_inspection.sh` / `src/run_inspection_with_mapping.sh`**：完整自动巡检入口（前者复用已有 SLAM 会话，后者自动重启并托管新建图会话）。

### 2. `camera/` — 顶部相机采图与二维码识别
面向无显示器 SSH 环境的相机采集与扫码模块，默认使用 V4L2 设备 `/dev/video0`。

- **`capture_photo.py`**：通过 GStreamer 在无界面终端下抓取 4K 静态图片并保存至 `camera/photos/`（运行时目录，已忽略）。
- **`scan_qr.py`**：多线程抓取视频帧并使用 OpenCV + `zxingcpp` 识别机柜二维码（默认匹配 `数字:8位数字` 格式），去重后将结果写入 `camera/qr_codes.json`。

### 3. `gimbal/` — 顶部云台驱动与 ROS 2 接口
基于 SocketCAN（`can0`，波特率 `1 Mbps`）驱动 JC 系列云台电机，启动脚本 `run_camera_gimbal_ros2.sh` 会自动检查并拉起 `can0`。详细接口见 [gimbal/接口文档/云台ROS接口文档.md](gimbal/接口文档/云台ROS接口文档.md)。

- **`lib/gimbal_driver/`**：底层 CAN 协议帧封装、电机控制、传输层与单元测试；配置文件位于 `lib/config.json`（默认限位：`yaw ±120°`，`pitch ±55°`）。
- **`ros2_gimbal.py`**：ROS 2 云台控制节点，启动时自动使能两轴并回零，提供 `/robot/cameras/top/{enable,set_angles,home,angles,task_status}` 等 JSON 接口。
- **`test_ros2.py` / `test_ros2.sh`**：ROS 2 接口联调测试脚本。

### 4. `lift/` — 顶部伸缩杆驱动与 ROS 2 接口（主用）
驱动山社 RS485（ModbusRTU）伸缩杆电机，控制顶部相机光心离地高度（默认光心偏移 `1.400 m`，有效范围 `1.400–1.900 m`），当前由 `robot_control` 自动巡检默认调用。详细接口见 [lift/接口文档/伸缩杆ros2接口.md](lift/接口文档/伸缩杆ros2接口.md)。

- **`lib/lift.py`**：底层 ModbusRTU 串口驱动与回零/定位逻辑。
- **`lift_ros2.py` / `run_lift_ros2.sh`**：ROS 2 伸缩杆控制节点，提供 `/robot/cameras/top/{set_height,height,at_target}` 与 `/robot/command_status` 话题。

### 5. `42lift/` — 步进伸缩杆驱动与 ROS 2 接口（备用/独立方案）
面向张大头 `ZDT_X42S` 第二代闭环步进电机的串口驱动（默认设备 `/dev/42lift`，波特率 `115200`）。详细说明见 [42lift/接口文档/42lift驱动使用与测试.md](42lift/接口文档/42lift驱动使用与测试.md)。

- **`lift_serial.py`**：底层串口协议与命令行测试工具（支持读位置、查状态、使能、相对运动等）。
- **`lift_ros2.py` / `run_lift_ros2.sh`**：对应的 ROS 2 控制节点与启动脚本。

### 6. `a2_sdk_build/` — 宇树 A2 官方示例构建封装
仅包含一份精简的 `CMakeLists.txt`，用于单独编译 `../unitree_sdk2/example/a2` 中的官方示例程序（避开其他机型示例的额外依赖）。

---

## 外部依赖（未纳入本仓库）

为保持仓库轻量，本仓库通过 `.gitignore` 排除了宇树官方上游仓库与编译产物。在新设备上部署编译前，需在工作空间根目录准备以下依赖：

- **ROS 2 Humble**（`/opt/ros/humble`）及 `rmw_fastrtps_cpp`
- **`unitree_sdk2/`**：克隆自 `https://github.com/unitreerobotics/unitree_sdk2` 并放置于本仓库根目录（`robot_control/CMakeLists.txt` 与 `a2_sdk_build/CMakeLists.txt` 会直接引用 `../unitree_sdk2`）
- *(可选)* `unitree_ros2/`、`unitree_slam/`（A2 官方 ROS 2 / SLAM 示例仓库）
- **Python 依赖**：`rclpy`、`opencv-python`、`numpy`、`zxingcpp`、`PyGObject (Gst)`、`pyserial`、`python-can` 等

---

## 快速开始

### 1. 编译 `robot_control`
```bash
cd /home/achieving/robot_ws/robot_control
source /opt/ros/humble/setup.bash
cmake -S . -B build
cmake --build build -j2
```

### 2. 常用运行入口
```bash
cd /home/achieving/robot_ws/robot_control

# 键盘遥控 A2W
python3 src/key_control_demo/keyboard_control.py

# 实时状态监控面板
./build/a2_status

# 单独启动 SLAM 建图并发布 /robot/slam_pose
./src/slam_position_demo/run.sh

# 单独初始化顶部伸缩杆与云台（自动回零）
./src/init_lift_gimbal.sh

# 完整自动巡检（自动管理建图 + 伸缩杆 + 云台 + 扫码 + 返航）
./src/run_inspection_with_mapping.sh
```

> **安全提示**：实机测试和自动巡检期间请保持终端焦点可用（`Space` 触发 `Damp()` 急停，`Esc` 触发 `StopMove()` 停车），并随时保留实体遥控器接管。
