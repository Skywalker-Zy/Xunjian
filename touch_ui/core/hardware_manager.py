"""Manages lift & gimbal ROS 2 driver processes and monitors live hardware telemetry."""

import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
from uuid import uuid4

from PyQt5.QtCore import QObject, QThread, pyqtSignal

try:
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Float64, String

    ROS2_AVAILABLE = True
except Exception:
    rclpy = None
    ROS2_AVAILABLE = False


WORKSPACE_DIR = Path(__file__).resolve().parents[2]
INIT_SCRIPT = WORKSPACE_DIR / "robot_control" / "src" / "init_lift_gimbal.sh"
PREFIX = "/robot/cameras/top"
LOW_PARK_HEIGHT_M = 1.40


class _RosMonitorWorker(QThread):
    """Background rclpy spin thread tracking lift & gimbal telemetry."""

    telemetry_updated = pyqtSignal(dict)
    log_message = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._stop_event = threading.Event()
        self._cmd_lock = threading.Lock()
        self._pending_cmds = []
        self._state = {
            "lift_online": False,
            "gimbal_online": False,
            "lift_height": None,
            "gimbal_yaw": None,
            "gimbal_pitch": None,
            "lift_homed": False,
            "gimbal_homed": False,
            "lift_error": "",
            "gimbal_error": "",
            "ros_available": ROS2_AVAILABLE,
        }
        self._last_height_ts = 0.0
        self._last_angles_ts = 0.0

    def queue_park(self):
        with self._cmd_lock:
            self._pending_cmds.append(("park",))

    def reset_homing_flags(self):
        self._state["lift_homed"] = False
        self._state["gimbal_homed"] = False
        self._state["lift_error"] = ""
        self._state["gimbal_error"] = ""

    def stop(self):
        self._stop_event.set()
        self.wait(2500)

    def run(self):
        if not ROS2_AVAILABLE:
            self.telemetry_updated.emit(dict(self._state))
            return

        owns_init = False
        if not rclpy.ok():
            rclpy.init(args=[])
            owns_init = True

        node = rclpy.create_node("touch_ui_monitor")
        events_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        latest_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        status_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        lift_pub = node.create_publisher(String, f"{PREFIX}/set_height", events_qos)
        gimbal_pub = node.create_publisher(String, f"{PREFIX}/set_angles", events_qos)

        def on_height(msg):
            self._state["lift_height"] = float(msg.data)
            self._last_height_ts = time.monotonic()

        def on_angles(msg):
            try:
                payload = json.loads(msg.data)
                if isinstance(payload, dict):
                    if "yaw" in payload:
                        self._state["gimbal_yaw"] = float(payload["yaw"])
                    if "pitch" in payload:
                        self._state["gimbal_pitch"] = float(payload["pitch"])
                    self._last_angles_ts = time.monotonic()
            except ValueError:
                pass

        def on_lift_arrival(msg):
            try:
                payload = json.loads(msg.data)
            except ValueError:
                return
            if not isinstance(payload, dict):
                return
            if payload.get("request_id") is None:
                st = payload.get("state")
                if st == "succeeded":
                    self._state["lift_homed"] = True
                    self._state["lift_error"] = ""
                elif st in ("failed", "rejected", "cancelled"):
                    self._state["lift_error"] = str(payload.get("reason") or st)

        def on_gimbal_status(msg):
            try:
                payload = json.loads(msg.data)
            except ValueError:
                return
            if not isinstance(payload, dict):
                return
            if payload.get("kind") == "startup_home":
                st = payload.get("state")
                if st == "succeeded":
                    self._state["gimbal_homed"] = True
                    self._state["gimbal_error"] = ""
                elif st in ("failed", "rejected", "cancelled"):
                    self._state["gimbal_error"] = str(payload.get("message") or st)

        node.create_subscription(Float64, f"{PREFIX}/height", on_height, latest_qos)
        node.create_subscription(String, f"{PREFIX}/angles", on_angles, latest_qos)
        node.create_subscription(String, f"{PREFIX}/at_target", on_lift_arrival, events_qos)
        node.create_subscription(String, f"{PREFIX}/task_status", on_gimbal_status, status_qos)

        last_emit = 0.0
        try:
            while not self._stop_event.is_set() and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)

                with self._cmd_lock:
                    cmds = list(self._pending_cmds)
                    self._pending_cmds.clear()

                for cmd in cmds:
                    if cmd[0] == "park":
                        req = f"park-{uuid4().hex[:8]}"
                        if gimbal_pub.get_subscription_count() > 0:
                            gimbal_pub.publish(
                                String(data=json.dumps({"yaw": 0.0, "pitch": 0.0, "request_id": req}))
                            )
                        if lift_pub.get_subscription_count() > 0:
                            lift_pub.publish(
                                String(data=json.dumps({"height_m": LOW_PARK_HEIGHT_M, "request_id": req}))
                            )
                        self.log_message.emit("已发送复位收纳指令（伸缩杆回零，云台归中 0°/0°）")

                now = time.monotonic()
                if now - last_emit >= 0.25:
                    last_emit = now
                    lift_pubs = node.count_publishers(f"{PREFIX}/height")
                    gimbal_pubs = node.count_publishers(f"{PREFIX}/angles")
                    self._state["lift_online"] = lift_pubs > 0 and (now - self._last_height_ts < 3.0)
                    self._state["gimbal_online"] = gimbal_pubs > 0 and (now - self._last_angles_ts < 3.0)
                    if self._state["lift_online"]:
                        self._state["lift_homed"] = True
                    if self._state["gimbal_online"]:
                        self._state["gimbal_homed"] = True
                    self.telemetry_updated.emit(dict(self._state))
        finally:
            try:
                node.destroy_node()
            except Exception:
                pass
            if owns_init and rclpy.ok():
                try:
                    rclpy.shutdown()
                except Exception:
                    pass


class HardwareManager(QObject):
    """Starts/stops init_lift_gimbal.sh and exposes live ROS 2 hardware status."""

    telemetry_updated = pyqtSignal(dict)
    log_message = pyqtSignal(str)
    driver_state_changed = pyqtSignal(str)

    def __init__(self, dry_run: bool = False, parent=None):
        super().__init__(parent)
        self.dry_run = dry_run
        self._proc = None
        self._log_thread = None
        self._latest = {
            "lift_online": dry_run,
            "gimbal_online": dry_run,
            "lift_height": 1.40 if dry_run else None,
            "gimbal_yaw": 0.0 if dry_run else None,
            "gimbal_pitch": 0.0 if dry_run else None,
            "lift_homed": dry_run,
            "gimbal_homed": dry_run,
            "lift_error": "",
            "gimbal_error": "",
            "ros_available": ROS2_AVAILABLE,
        }
        self._monitor = None
        if not dry_run:
            self._monitor = _RosMonitorWorker(self)
            self._monitor.telemetry_updated.connect(self._on_telemetry)
            self._monitor.log_message.connect(self.log_message)
            self._monitor.start()

    @property
    def telemetry(self) -> dict:
        return dict(self._latest)

    def is_ready(self) -> bool:
        if self.dry_run:
            return True
        return bool(self._latest.get("lift_online") and self._latest.get("gimbal_online"))

    def _on_telemetry(self, data: dict):
        self._latest = data
        self.telemetry_updated.emit(data)

    def start_drivers(self):
        if self.dry_run:
            self.telemetry_updated.emit(dict(self._latest))
            self.driver_state_changed.emit("模拟硬件已就绪")
            return
        if self.is_ready():
            self.driver_state_changed.emit("已连接运行中的伸缩杆与云台")
            return
        if self._proc is not None and self._proc.poll() is None:
            self.driver_state_changed.emit("伸缩杆与云台正在初始化回零...")
            return
        if not INIT_SCRIPT.exists():
            self.log_message.emit(f"未找到硬件启动脚本：{INIT_SCRIPT}")
            return

        if self._monitor is not None:
            self._monitor.reset_homing_flags()

        env = os.environ.copy()
        env.setdefault("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
        self._proc = subprocess.Popen(
            ["bash", str(INIT_SCRIPT)],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            env=env,
            start_new_session=True,
        )
        self.driver_state_changed.emit("正在初始化伸缩杆与云台（自动回零中）...")
        self.log_message.emit("已启动 init_lift_gimbal.sh")

        def _read_logs(proc):
            try:
                for line in proc.stdout:
                    text = line.strip()
                    if text:
                        self.log_message.emit(f"[硬件] {text}")
            except Exception:
                pass
            code = proc.wait()
            self.driver_state_changed.emit(f"硬件驱动已停止 (退出码 {code})")

        self._log_thread = threading.Thread(target=_read_logs, args=(self._proc,), daemon=True)
        self._log_thread.start()

    def stop_drivers(self):
        proc = self._proc
        self._proc = None
        if proc is not None and proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                proc.wait(timeout=2)

    def restart_drivers(self):
        if self.dry_run:
            self.driver_state_changed.emit("模拟硬件已重启")
            return
        self.stop_drivers()
        time.sleep(0.3)
        self.start_drivers()

    def park_hardware(self):
        if self.dry_run:
            self._latest["lift_height"] = LOW_PARK_HEIGHT_M
            self._latest["gimbal_yaw"] = 0.0
            self._latest["gimbal_pitch"] = 0.0
            self.telemetry_updated.emit(dict(self._latest))
            self.log_message.emit("模拟复位收纳完成")
            return
        if self._monitor is not None:
            self._monitor.queue_park()

    def shutdown(self):
        self.stop_drivers()
        if self._monitor is not None:
            self._monitor.stop()
