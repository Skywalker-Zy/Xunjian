# touch_ui — 推车 7 寸触摸屏交互扫描终端

面向 **7 寸 `1024×600` 触摸屏** 的机柜二维码巡检交互程序，直接复用现有山社伸缩杆（`/dev/robot_lift`）、CAN 云台（`can0`）、4K 相机（`/dev/video0`）以及 `robot_control/src/run_scan_left_qr.sh` 扫描流程。

---

## 功能概览

- **实时相机画面与对齐参考区**：待机时实时预览 `/dev/video0` 并叠加 `28%–72%` 有效扫码对齐框；开始扫描时自动释放并交接相机给 `run_scan_left_qr.sh`，扫描期间通过 `/dev/shm` 保持实时画面可见。
- **大触控操作按钮**：列号加减 / 快捷列切换、开始扫描、紧急停止、下一列、重扫本列、初始化/重启硬件、复位收纳（降杆回零 + 云台归中 `0°/0°`）。
- **扫描结果实时更新**：实时解析 `run_scan_left_qr.sh` 输出，识别到新二维码立即更新右侧清单与计数（不限每列个数）。
- **历史查看与防误触清除**：
  - 当前各列最新存档：`camera/qr_codes.json`（完全兼容原脚本格式）
  - 历史扫描记录：`touch_ui/data/history.json`（记录每次扫描时间、列号、状态、耗时与完整二维码清单）
  - 支持清除当前列、清空全部列存档、清空历史记录或一键全部清空（均带二次确认）。
- **谷歌小恐龙防烧屏屏保**：点击顶部「屏保」进入纯黑底动态小恐龙跑酷屏保（支持自动屏保轻触唤醒，也可点「自己玩一局」手动跳跃）；进入屏保时自动暂停相机取流以降低发热。

---

## 常用指令

进入目录：
```bash
cd /home/achieving/robot_ws/touch_ui
```

### 1. 启动界面（桌面终端 / SSH 均可）
```bash
./run_touch_ui.sh
```
脚本在 SSH 下会自动检测当前本机桌面显示号（`:1` / `:0`）与 `XAUTHORITY`，直接全屏显示到 7 寸触摸屏上。

常用启动参数：
- `./run_touch_ui.sh --windowed`：以 `1024×600` 窗口模式运行（方便接大屏或调试）
- `./run_touch_ui.sh --no-auto-hw`：启动时不自动拉起 `init_lift_gimbal.sh`，改由界面手动点击「初始化硬件」
- `./run_touch_ui.sh --dry-run --windowed`：无硬件模拟模式（不驱动电机和真实相机）
- 远程 VNC 预览（投到电脑看）：
  ```bash
  QT_QPA_PLATFORM=vnc:size=1024x600 ./run_touch_ui.sh
  ```
  随后用 VNC 客户端连接 `<Jetson_IP>:5900`。

### 2. SSH 远程安全停止（清残留 → 自动复位 → 全部退出）
```bash
/home/achieving/robot_ws/touch_ui/stop_touch_ui.sh
```
无需任何参数，自动按顺序执行：
1. 停止残留的扫码进程（`scan_left_qr.py` / `scan_qr.py`）并释放相机；
2. 若伸缩杆/云台驱动在线，自动发送复位收纳指令（云台归中 `0°/0°`、伸缩杆回零 `1.40 m`）并等待到位；
3. 安全关闭 `touch_ui` 及伸缩杆/云台驱动进程，清理 `/dev/shm/touch_ui_preview.jpg`。

### 3. SSH 远程一键重启到 7 寸屏
```bash
/home/achieving/robot_ws/touch_ui/restart_touch_ui.sh
```
会先执行 `stop_touch_ui.sh` 完成清理复位并退出，再在后台重新全屏拉起 `touch_ui`，不占用当前 SSH 终端。

---

## 开机自启与常亮屏维护

当前 Orin NX 已配置：
- `/etc/gdm3/custom.conf`：开机免密自动登录 `achieving` 桌面（原文件备份在 `/etc/gdm3/custom.conf.bak`）
- `~/.config/autostart/no-screen-blank.desktop`：关闭 X11 DPMS 与黑屏保护（配合 GNOME 永不息屏/不锁屏）
- `~/.config/autostart/touch-ui.desktop`：开机进桌面后调用 `autostart_touch_ui.sh` 延迟 3 秒全屏启动 `touch_ui`

常用维护命令：
```bash
# 查看开机自启日志
tail -f /home/achieving/robot_ws/touch_ui/data/autostart.log

# 临时关闭开机自启
mv ~/.config/autostart/touch-ui.desktop ~/.config/autostart/touch-ui.desktop.disabled

# 恢复开机自启
mv ~/.config/autostart/touch-ui.desktop.disabled ~/.config/autostart/touch-ui.desktop
```

---

## 目录结构

```text
touch_ui/
├── main.py                  # 主程序入口（带 /tmp/touch_ui.lock 单实例锁与信号安全退出）
├── run_touch_ui.sh          # 启动脚本（自动加载 ROS 2 并识别本机 X11 显示）
├── stop_touch_ui.sh         # SSH 远程安全停止（清残留 -> 硬件复位 -> 全部退出）
├── restart_touch_ui.sh      # SSH 远程一键重启到 7 寸屏
├── autostart_touch_ui.sh    # 开机自启包装脚本（日志输出至 data/autostart.log）
├── core/
│   ├── camera_preview.py    # 双模式实时预览（待机直连 GStreamer / 扫描期读取 /dev/shm）
│   ├── hardware_manager.py  # 伸缩杆与云台驱动管理及 ROS 2 实时状态监控
│   ├── park_and_wait.py     # 退出前硬件复位收纳等待助手
│   ├── scan_runner.py       # 调用 run_scan_left_qr.sh 并实时解析进度与二维码
│   └── storage.py           # 本地存储管理（camera/qr_codes.json + data/history.json）
├── ui/
│   ├── main_window.py       # 1024x600 主扫描界面
│   ├── preview_widget.py    # 实时画面与 28%-72% 对齐参考框组件
│   ├── dialogs.py           # 历史查看、清除结果与二次确认弹窗
│   ├── screensaver.py       # 谷歌小恐龙防烧屏屏保（自动跑酷 + 手动试玩）
│   └── theme.qss            # 深色工业高对比度触控样式表
└── data/                    # 运行时本地数据（已写入 .gitignore）
    ├── history.json         # 历史扫描记录
    └── autostart.log        # 开机自启 / 后台重启日志
```
