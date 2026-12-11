#!/usr/bin/env python3
"""ROS 2 topic interface for the 42lift Emm motor driver."""

import math
import time
from contextlib import suppress
from queue import Empty as QueueEmpty, Queue
from threading import Event, Lock, Thread

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Empty, Float64, Int64, String

from lift_serial import BAUD_RATE, SERIAL_PORT, DriveError, LiftConfig, LiftSerial, MotorStatus


# ROS 2 topic path components cannot start with a digit.
PREFIX = "/robot/lift42"
ZERO_HEIGHT_PULSES = -10_000
FULL_HEIGHT_PULSES = -430_000
PULSE_TRAVEL = ZERO_HEIGHT_PULSES - FULL_HEIGHT_PULSES
MAX_HEIGHT_M = 0.60
POLL_SECONDS = 0.1
STALL_FLAGS = MotorStatus.STALLED | MotorStatus.STALL_PROTECTION


def clamp_pulses(pulses):
    return max(FULL_HEIGHT_PULSES, min(ZERO_HEIGHT_PULSES, pulses))


def pulses_to_height(pulses):
    # Feedback uses the actual position, including positions outside the command range.
    return MAX_HEIGHT_M * (ZERO_HEIGHT_PULSES - pulses) / PULSE_TRAVEL


def height_to_pulses(height_m):
    ratio = max(0.0, min(MAX_HEIGHT_M, height_m)) / MAX_HEIGHT_M
    return round(ZERO_HEIGHT_PULSES - ratio * PULSE_TRAVEL)


class ShutdownRequested(Exception):
    pass


class LiftNode(Node):
    def __init__(self):
        super().__init__("lift42_controller")
        port = self.declare_parameter("serial_port", SERIAL_PORT).value
        baud_rate = self.declare_parameter("baud_rate", BAUD_RATE).value
        self._rpm = float(self.declare_parameter("speed_rpm", 400.0).value)
        self._home_timeout = float(self.declare_parameter("home_timeout_s", 45.0).value)
        self._auto_home = self.declare_parameter("auto_home_on_start", True).value
        self._tolerance = self.declare_parameter("position_tolerance_pulses", 10).value
        self._serial_config = LiftConfig(port=port, baud_rate=baud_rate)
        if not 1 <= self._rpm <= 3000:
            raise ValueError("speed_rpm 必须在 1 到 3000 之间")
        if not math.isfinite(self._home_timeout) or self._home_timeout <= 0:
            raise ValueError("home_timeout_s 必须是有限正数")
        if self._tolerance < 0:
            raise ValueError("position_tolerance_pulses 不能为负数")

        self._closing = Event()
        self._command_lock = Lock()
        self._commands = Queue()
        self._homed = False
        self._pulses_pub = self.create_publisher(Int64, f"{PREFIX}/pulses", 10)
        self._height_pub = self.create_publisher(Float64, f"{PREFIX}/height", 10)
        self._status_pub = self.create_publisher(String, f"{PREFIX}/status", 10)
        self.create_subscription(Empty, f"{PREFIX}/home", self._on_home, 10)
        self.create_subscription(Int64, f"{PREFIX}/set_pulses", self._on_pulses, 10)
        self.create_subscription(Float64, f"{PREFIX}/set_height", self._on_height, 10)
        self.create_subscription(Float64, f"{PREFIX}/set_speed", self._on_speed, 10)
        if self._auto_home:
            self._submit(None)
        self._worker = Thread(target=self._serial_loop, name="42lift-serial")
        self._worker.start()

    def _report(self, message, console_text, *, warning=False):
        if self._closing.is_set() or not rclpy.ok(context=self.context):
            return
        self._status_pub.publish(String(data=message))
        log = self.get_logger()
        if warning:
            log.warning(console_text)
        else:
            log.info(console_text)

    def _submit(self, target):
        if self._closing.is_set():
            self.get_logger().warning("指令已拒绝，串口线程不可用")
            return
        if not self._command_lock.acquire(blocking=False):
            self._report("rejected: lift is busy", "指令已拒绝，伸缩杆正在执行上一条指令", warning=True)
            return
        self._commands.put_nowait((target, self._rpm))

    def _on_home(self, _message):
        self._submit(None)

    def _on_pulses(self, message):
        target = clamp_pulses(message.data)
        if target != message.data:
            self._report(
                f"clamped: {message.data} -> {target} pulses",
                f"脉冲目标超限，已从 {message.data} 限制到 {target} 脉冲",
            )
        self._submit(target)

    def _on_height(self, message):
        if not math.isfinite(message.data):
            self._report("rejected: height must be finite", "高度指令已拒绝，高度值必须为有限数字", warning=True)
            return
        target = height_to_pulses(message.data)
        if not 0 <= message.data <= MAX_HEIGHT_M:
            self._report(
                f"clamped: {message.data:g} m -> {target} pulses",
                f"高度目标 {message.data:g} 米超限，已限制到 {target} 脉冲",
            )
        self._submit(target)

    def _on_speed(self, message):
        if not 1 <= message.data <= 3000:
            self._report(
                "rejected: speed must be between 1 and 3000 RPM",
                "速度指令已拒绝，电机转速须在 1 到 3000 转/分钟之间",
                warning=True,
            )
            return
        self._rpm = message.data
        self._report(
            f"speed: {self._rpm:g} RPM for the next height command",
            f"已设置下一条位置指令的速度为 {self._rpm:g} 转/分钟",
        )

    def _ensure_running(self):
        if self._closing.is_set():
            raise ShutdownRequested

    def _feedback(self, drive):
        pulses = drive.read_position_pulses()
        if not self._closing.is_set() and rclpy.ok(context=self.context):
            self._pulses_pub.publish(Int64(data=pulses))
            if self._homed:
                self._height_pub.publish(Float64(data=pulses_to_height(pulses)))
        return pulses

    def _serial_loop(self):
        try:
            with LiftSerial(config=self._serial_config) as drive:
                next_state = "automatic home queued" if self._auto_home else "waiting for home"
                console_state = "即将自动回零" if self._auto_home else "等待回零指令"
                self._report(
                    f"connected: {self._serial_config.port}; {next_state}",
                    f"已连接串口 {self._serial_config.port}，{console_state}",
                )
                while not self._closing.is_set():
                    try:
                        target, rpm = self._commands.get(timeout=POLL_SECONDS)
                    except QueueEmpty:
                        self._feedback(drive)
                        continue
                    try:
                        self._ensure_running()
                        if target is None:
                            self._home(drive)
                        elif not self._homed:
                            self._report(
                                "rejected: home the lift first", "位置指令已拒绝，请先回零", warning=True,
                            )
                        else:
                            self._move_with_recovery(drive, target, rpm)
                    except ShutdownRequested:
                        self._stop_after_failure(drive)
                        break
                    except (DriveError, OSError, ValueError) as error:
                        self._stop_after_failure(drive)
                        self._report(f"failed: {error}", f"指令执行失败（{error}）", warning=True)
                    finally:
                        self._command_lock.release()
        except (DriveError, OSError, ValueError) as error:
            self._report(f"serial unavailable: {error}", f"串口不可用（{error}）", warning=True)
            self._closing.set()

    def _stop_after_failure(self, drive):
        try:
            drive.stop()
        except (DriveError, OSError) as error:
            self._report(
                f"stop could not be confirmed: {error}",
                f"停止指令未能确认（{error}）",
                warning=True,
            )

    def _home(self, drive):
        self._ensure_running()
        self._homed = False
        drive.enable()
        self._report("homing: using the motor driver's default mode", "开始按驱动器默认设置回零")
        drive.start_home(timeout=self._home_timeout)
        while True:
            self._ensure_running()
            if drive.poll_home() is not None:
                self._homed = True
                pulses = self._feedback(drive)
                self._report(f"homed: {pulses} pulses", f"回零完成，当前位置 {pulses} 脉冲")
                return
            self._feedback(drive)
            self._closing.wait(POLL_SECONDS)

    def _try_move(self, drive, target, rpm):
        self._ensure_running()
        if drive.read_motor_status() & STALL_FLAGS:
            return False
        current = self._feedback(drive)
        nominal_seconds = abs(target - current) * 60 / (drive.config.emm_pulses_per_rev * rpm)
        deadline = time.monotonic() + max(45.0, 2 * nominal_seconds + 3.0)
        try:
            drive.enable()
            drive.move_pulses(target, rpm, absolute=True)
        except DriveError:
            if drive.read_motor_status() & STALL_FLAGS:
                return False
            raise
        while time.monotonic() < deadline:
            self._ensure_running()
            status = drive.read_motor_status()
            if status & STALL_FLAGS:
                return False
            current = self._feedback(drive)
            if status & MotorStatus.AT_TARGET and abs(current - target) <= self._tolerance:
                self._report(
                    f"at_target: {current} pulses (target {target})",
                    f"已到位，当前位置 {current} 脉冲，目标 {target} 脉冲",
                )
                return True
            self._closing.wait(POLL_SECONDS)
        raise TimeoutError(f"target {target} pulses not reached; last position {current}")

    def _clear_for_retry(self, drive):
        self._ensure_running()
        # FE may be rejected while protection is already latched.
        with suppress(DriveError):
            drive.stop()
        try:
            drive.clear_stall()
        except DriveError as error:
            self._report(
                f"stall reset rejected: {error}", f"驱动器拒绝解除堵转保护（{error}）", warning=True,
            )
            return False
        if drive.read_motor_status() & STALL_FLAGS:
            self._report(
                "stall flags remain asserted after reset", "解除保护后仍检测到堵转", warning=True,
            )
            return False
        return True

    def _move_with_recovery(self, drive, target, rpm):
        self._report(
            f"moving: {target} pulses at {rpm:g} RPM",
            f"开始运动，目标 {target} 脉冲，电机速度 {rpm:g} 转/分钟",
        )
        if self._try_move(drive, target, rpm):
            return
        for attempt in (1, 2):
            self._report(
                f"stall: reset and retry {attempt}/2 for {target} pulses",
                f"检测到堵转，第 {attempt}/2 次尝试解除保护并重试目标 {target} 脉冲",
                warning=True,
            )
            if self._clear_for_retry(drive) and self._try_move(drive, target, rpm):
                return
        self._report(
            f"stall persists at target {target}; starting automatic home",
            f"目标 {target} 脉冲仍然堵转，准备自动回零",
            warning=True,
        )
        if not self._clear_for_retry(drive):
            raise DriveError("protection could not be cleared before automatic home")
        self._home(drive)
        self._report(f"retry_after_home: {target} pulses", f"自动回零后重试原目标 {target} 脉冲")
        if not self._try_move(drive, target, rpm):
            raise DriveError(f"stall after automatic home; target {target} pulses abandoned")

    def close(self):
        self._closing.set()
        self._worker.join()


def main():
    rclpy.init()
    node = None
    try:
        node = LiftNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
