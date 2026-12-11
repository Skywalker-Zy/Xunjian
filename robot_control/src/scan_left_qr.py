#!/usr/bin/python3
"""Scan the robot's left side using the running lift and gimbal controllers."""

import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
from uuid import uuid4

if __name__ == "__main__" and os.environ.get("ROS_DISTRO") != "humble":
    os.execv(
        "/bin/bash",
        [
            "bash",
            "-c",
            'source /opt/ros/humble/setup.bash && exec /usr/bin/python3 "$@"',
            "scan_left_qr",
            str(Path(__file__).resolve()),
            *sys.argv[1:],
        ],
    )

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64, String


# 低位和高位扫描参数。正负号表示俯仰方向。
SCAN_MAX_PITCH_DEG = 55.0
SWEEP_SECONDS = 10.0
UPPER_END_PITCH_DEG = -30.0
UPPER_SWEEP_SECONDS = 5.0
PITCH_STEP_DEG = 5.0
LEFT_YAW_DEG = 90.0
LOW_HEIGHT_M = 1.4
HIGH_HEIGHT_M = 1.9

HEIGHT_TOLERANCE_M = 0.005
LIFT_TIMEOUT_S = 75.0
GIMBAL_TIMEOUT_S = 20.0
PREFIX = "/robot/cameras/top"
RESULT_TOPIC = "/robot/inspection/left_qr/status"
QR_SCRIPT = Path(__file__).resolve().parents[2] / "camera" / "scan_qr.py"


def log(message):
    print(message, flush=True)


class QrCapture:
    """Collect QR events from the existing camera process for this run."""

    def __init__(self, column):
        self.ready = threading.Event()
        self.codes = {}
        self.process = subprocess.Popen(
            [sys.executable, str(QR_SCRIPT), str(column)],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            start_new_session=True,
        )
        self.reader = threading.Thread(target=self.read_output, daemon=True)
        self.reader.start()

    def read_output(self):
        for line in self.process.stdout:
            line = line.strip()
            if line == "QR reader ready":
                self.ready.set()
            elif line.startswith("QR: "):
                try:
                    value = json.loads(line[4:])
                except ValueError:
                    continue
                if isinstance(value, str):
                    self.codes[value] = None
                    log(f"识别到二维码：{json.dumps(value, ensure_ascii=False)}")
            elif line:
                log(line)

    def check(self):
        code = self.process.poll()
        if code is not None:
            raise RuntimeError(f"二维码识别进程提前退出，退出码 {code}")

    def close(self):
        interrupted = self.process.poll() is None
        if interrupted:
            try:
                self.process.send_signal(signal.SIGINT)
            except ProcessLookupError:
                interrupted = False
        try:
            code = self.process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
            raise RuntimeError("二维码识别进程未能在退出时释放相机")
        finally:
            self.reader.join()
            self.process.stdout.close()
        if not interrupted or code != 0:
            raise RuntimeError(f"二维码识别进程异常退出，退出码 {code}")


class LeftQrScan(Node):
    def __init__(self, request_id, column):
        super().__init__("left_qr_scan")
        self.request_id = request_id
        self.column = column
        self.stage = "waiting_for_controllers"
        self.sequence = 0
        self.active_id = None
        self.reply = None
        self.height = None
        self.height_received_at = 0.0
        self.camera = None
        self.qr_codes = []
        events = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        latest = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.lift = self.create_publisher(String, f"{PREFIX}/set_height", events)
        self.gimbal = self.create_publisher(String, f"{PREFIX}/set_angles", events)
        self.result = self.create_publisher(String, RESULT_TOPIC, latest)
        self.create_subscription(
            String, f"{PREFIX}/at_target", self.on_feedback, events
        )
        self.create_subscription(
            String, f"{PREFIX}/task_status", self.on_feedback, events
        )
        self.create_subscription(
            Float64, f"{PREFIX}/height", self.on_height, latest
        )

    def on_feedback(self, message):
        try:
            status = json.loads(message.data)
        except ValueError:
            return
        if not isinstance(status, dict) or self.active_id is None:
            return
        if status.get("request_id") != self.active_id:
            return
        if status.get("state") in ("succeeded", "failed", "rejected", "cancelled"):
            self.reply = status

    def on_height(self, message):
        self.height = message.data
        self.height_received_at = time.monotonic()

    def wait_until(self, ready, timeout, description):
        deadline = time.monotonic() + timeout
        while True:
            if self.camera is not None:
                self.camera.check()
            if ready():
                return
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise RuntimeError(f"等待超时：{description}")
            rclpy.spin_once(self, timeout_sec=min(0.05, remaining))

    def send(self, publisher, target, timeout, description):
        self.sequence += 1
        self.active_id = f"{self.request_id}-{self.sequence}"
        self.reply = None
        try:
            if publisher.get_subscription_count() == 0:
                raise RuntimeError(f"{description}：控制节点已断开")
            publisher.publish(
                String(data=json.dumps({"request_id": self.active_id, **target}))
            )
            self.wait_until(lambda: self.reply is not None, timeout, description)
            if self.reply["state"] != "succeeded":
                reason = self.reply.get("reason") or self.reply.get("message")
                raise RuntimeError(f"{description}：{reason or self.reply['state']}")
            if self.reply.get("clamped_axes"):
                raise RuntimeError(f"{description}：目标被云台限幅为 {self.reply['targets']}")
        finally:
            self.active_id = None

    def set_height(self, target):
        sent_at = time.monotonic()
        description = f"伸缩杆到达 {target:.2f} m"
        self.send(self.lift, {"height_m": target}, LIFT_TIMEOUT_S, description)
        self.wait_until(
            lambda: (
                self.height_received_at >= sent_at
                and self.height is not None
                and abs(self.height - target) <= HEIGHT_TOLERANCE_M
            ),
            3.0,
            f"{description}的高度回读",
        )

    def sweep(self, start_pitch, end_pitch, duration):
        steps = max(1, math.ceil(abs(end_pitch - start_pitch) / PITCH_STEP_DEG))
        interval = duration / steps
        for step in range(1, steps + 1):
            next_step_at = time.monotonic() + interval
            pitch = start_pitch + (end_pitch - start_pitch) * step / steps
            log(f"云台俯仰目标 {pitch:.1f}°")
            self.send(self.gimbal, {"pitch": pitch}, GIMBAL_TIMEOUT_S, f"俯仰 {pitch:.1f}° 到位")
            remaining = next_step_at - time.monotonic()
            while remaining > 0:
                self.camera.check()
                rclpy.spin_once(self, timeout_sec=min(remaining, 0.05))
                remaining = next_step_at - time.monotonic()

    def set_stage(self, stage, description):
        self.stage = stage
        log(description)

    def run(self):
        self.wait_until(
            lambda: (
                self.lift.get_subscription_count() > 0
                and self.gimbal.get_subscription_count() > 0
                and self.count_publishers(f"{PREFIX}/at_target") > 0
                and self.count_publishers(f"{PREFIX}/task_status") > 0
                and self.count_publishers(f"{PREFIX}/height") > 0
            ),
            10.0,
            "伸缩杆和云台的 ROS 2 接口，请先运行 ./src/init_lift_gimbal.sh",
        )

        self.set_stage("home_lift", f"伸缩杆回零，光心高度 {LOW_HEIGHT_M:.2f} m")
        self.set_height(LOW_HEIGHT_M)
        self.set_stage("aim_left", f"云台朝左：偏航 {LEFT_YAW_DEG:g}°，俯仰 {SCAN_MAX_PITCH_DEG:g}°")
        self.send(
            self.gimbal,
            {"yaw": LEFT_YAW_DEG, "pitch": SCAN_MAX_PITCH_DEG},
            GIMBAL_TIMEOUT_S,
            "云台到达左侧起扫位置",
        )

        self.set_stage("start_qr_reader", "启动二维码识别")
        self.camera = QrCapture(self.column)
        try:
            self.wait_until(self.camera.ready.is_set, 10.0, "二维码识别进程就绪")
            self.set_stage("lower_sweep", f"低位俯仰扫描 {SCAN_MAX_PITCH_DEG:g}° → 0°，约 {SWEEP_SECONDS:g} 秒")
            self.sweep(SCAN_MAX_PITCH_DEG, 0.0, SWEEP_SECONDS)

            self.set_stage("raise_lift", f"伸缩杆升到 {HIGH_HEIGHT_M:.2f} m")
            self.set_height(HIGH_HEIGHT_M)
            self.set_stage(
                "upper_sweep",
                f"高位俯仰扫描 0° → {UPPER_END_PITCH_DEG:g}°，约 {UPPER_SWEEP_SECONDS:g} 秒",
            )
            self.sweep(0.0, UPPER_END_PITCH_DEG, UPPER_SWEEP_SECONDS)
            self.set_stage("level_gimbal", "云台俯仰回到 0°，到位后降杆")
            self.send(self.gimbal, {"pitch": 0.0}, GIMBAL_TIMEOUT_S, "云台俯仰回到 0°")
        finally:
            already_failed = sys.exc_info()[0] is not None
            camera, self.camera = self.camera, None
            try:
                camera.close()
            except RuntimeError as error:
                if not already_failed:
                    raise
                log(f"相机清理：{error}")
            finally:
                self.qr_codes = list(camera.codes)

        self.set_stage("lower_lift", f"伸缩杆降到 {LOW_HEIGHT_M:.2f} m")
        self.set_height(LOW_HEIGHT_M)
        self.stage = "done"

    def report(self, state, reason):
        payload = json.dumps(
            {
                "request_id": self.request_id,
                "state": state,
                "stage": self.stage,
                "reason": reason,
                "qr_codes": self.qr_codes,
            },
            ensure_ascii=False,
        )
        self.result.publish(String(data=payload))
        log(payload)
        wait_for_acks = getattr(self.result, "wait_for_all_acked", None)
        if wait_for_acks is not None:
            wait_for_acks(Duration(seconds=1))
        rclpy.spin_once(self, timeout_sec=0.5)


def handle_stop(_signum, _frame):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description="扫描机身左侧机柜二维码")
    parser.add_argument("column", nargs="?", type=int, default=1, help="QR scan column (default: 1)")
    options = parser.parse_args()
    if options.column < 1:
        parser.error("column must be a positive integer")
    if any(not math.isfinite(value) or value <= 0 for value in (
        SCAN_MAX_PITCH_DEG, SWEEP_SECONDS, UPPER_SWEEP_SECONDS, PITCH_STEP_DEG
    )):
        parser.error("低位扫描角度、扫描时间和步长必须为有限正数")
    if not math.isfinite(UPPER_END_PITCH_DEG) or UPPER_END_PITCH_DEG == 0:
        parser.error("高位扫描终点必须为非零的有限角度")

    with Path(__file__).open("rb") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            log("已有左侧扫描任务在运行")
            return 1

        signal.signal(signal.SIGTERM, handle_stop)
        signal.signal(signal.SIGHUP, handle_stop)
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = LeftQrScan(uuid4().hex, options.column)
        try:
            log(f"开始左侧扫描，任务编号 {node.request_id}")
            try:
                node.run()
            except KeyboardInterrupt:
                node.report("cancelled", "扫描被中断")
                return 130
            except (RuntimeError, OSError) as error:
                log(f"扫描失败：{error}")
                node.report("failed", str(error))
                return 1
            log(f"扫描完成，识别到 {len(node.qr_codes)} 种二维码")
            node.report("succeeded", "扫描完成")
            return 0
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
