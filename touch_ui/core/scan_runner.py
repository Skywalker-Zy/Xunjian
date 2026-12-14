"""Runs robot_control/src/run_scan_left_qr.sh and streams real-time progress and QR codes."""

import json
import os
from pathlib import Path
import re
import signal
import subprocess
import time

from PyQt5.QtCore import QThread, pyqtSignal

from .camera_preview import PREVIEW_SHM_PATH


WORKSPACE_DIR = Path(__file__).resolve().parents[2]
SCAN_SCRIPT = WORKSPACE_DIR / "robot_control" / "src" / "run_scan_left_qr.sh"
QR_LINE_PREFIX = "识别到二维码："
PITCH_RE = re.compile(r"云台俯仰目标\s*(-?\d+(?:\.\d+)?)°")


class ScanRunner(QThread):
    """Wraps run_scan_left_qr.sh for real-time touchscreen updates and safe cancellation."""

    qr_detected = pyqtSignal(str)
    stage_changed = pyqtSignal(str, int)
    log_line = pyqtSignal(str)
    finished_result = pyqtSignal(dict)

    def __init__(self, column: int, dry_run: bool = False, parent=None):
        super().__init__(parent)
        self.column = int(column)
        self.dry_run = dry_run
        self._proc = None
        self._cancelled = False
        self._phase = "init"

    def request_stop(self):
        """Gracefully interrupt scan_left_qr.py so camera releases /dev/video0 cleanly."""
        self._cancelled = True
        proc = self._proc
        if proc is not None and proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGINT)
            except ProcessLookupError:
                pass

    def _estimate_progress(self, line: str):
        if "伸缩杆回零" in line:
            self._phase = "home_lift"
            return "伸缩杆回零 (1.40 m)...", 8
        if "云台朝左" in line:
            self._phase = "aim_left"
            return "云台转向左侧起扫位置...", 16
        if "启动二维码识别" in line:
            self._phase = "start_qr"
            return "启动 4K 二维码识别...", 22
        if "低位俯仰扫描" in line:
            self._phase = "lower_sweep"
            return "低位俯仰扫描 (55° → 0°)...", 26
        if "伸缩杆升到" in line:
            self._phase = "raise_lift"
            return "伸缩杆升至高位 (1.90 m)...", 66
        if "高位俯仰扫描" in line:
            self._phase = "upper_sweep"
            return "高位俯仰扫描 (0° → -30°)...", 74
        if "云台俯仰回到 0°" in line:
            self._phase = "level"
            return "云台回平 0°...", 92
        if "伸缩杆降到" in line:
            self._phase = "lower_lift"
            return "伸缩杆降回低位 (1.40 m)...", 96

        match = PITCH_RE.search(line)
        if match:
            pitch = float(match.group(1))
            if self._phase == "lower_sweep":
                frac = max(0.0, min(1.0, (55.0 - pitch) / 55.0))
                return f"低位扫描中 · 俯仰 {pitch:.0f}°", int(26 + frac * 38)
            if self._phase == "upper_sweep":
                frac = max(0.0, min(1.0, abs(pitch) / 30.0))
                return f"高位扫描中 · 俯仰 {pitch:.0f}°", int(74 + frac * 17)
        return None

    def _run_dry(self):
        started = time.monotonic()
        codes = []
        steps = [
            ("伸缩杆回零 (1.40 m)...", 10, None),
            ("云台转向左侧起扫位置...", 20, None),
            ("低位俯仰扫描 (55° → 0°)...", 35, f"1:{self.column}0010001"),
            ("低位扫描中 · 俯仰 30°", 50, f"2:{self.column}0010002"),
            ("低位扫描中 · 俯仰 5°", 62, f"3:{self.column}0010003"),
            ("伸缩杆升至高位 (1.90 m)...", 72, None),
            ("高位俯仰扫描 (0° → -30°)...", 84, f"4:{self.column}0010004"),
            ("高位扫描中 · 俯仰 -25°", 92, f"5:{self.column}0010005"),
            ("伸缩杆降回低位 (1.40 m)...", 97, None),
        ]
        for text, pct, qr in steps:
            if self._cancelled:
                self.finished_result.emit({
                    "column": self.column,
                    "state": "cancelled",
                    "codes": codes,
                    "duration_s": time.monotonic() - started,
                    "reason": "操作员手动停止",
                })
                return
            self.stage_changed.emit(text, pct)
            self.log_line.emit(text)
            if qr is not None:
                codes.append(qr)
                self.qr_detected.emit(qr)
            for _ in range(7):
                if self._cancelled:
                    break
                time.sleep(0.1)
        self.stage_changed.emit("扫描完成", 100)
        self.finished_result.emit({
            "column": self.column,
            "state": "succeeded",
            "codes": codes,
            "duration_s": time.monotonic() - started,
            "reason": "模拟扫描完成",
        })

    def run(self):
        if self.dry_run:
            self._run_dry()
            return

        started = time.monotonic()
        detected = []
        seen = set()
        final_payload = None
        last_error_line = ""

        env = os.environ.copy()
        env["QR_PREVIEW_PATH"] = str(PREVIEW_SHM_PATH)
        env["PYTHONUNBUFFERED"] = "1"
        env.setdefault("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")

        try:
            self._proc = subprocess.Popen(
                ["bash", str(SCAN_SCRIPT), str(self.column)],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                encoding="utf-8",
                errors="replace",
                env=env,
                start_new_session=True,
            )
        except OSError as exc:
            self.finished_result.emit({
                "column": self.column,
                "state": "failed",
                "codes": [],
                "duration_s": 0.0,
                "reason": f"无法启动扫描脚本: {exc}",
            })
            return

        self.stage_changed.emit("正在启动扫描任务...", 3)
        try:
            for raw_line in self._proc.stdout:
                line = raw_line.strip()
                if not line:
                    continue
                self.log_line.emit(line)

                if line.startswith(QR_LINE_PREFIX):
                    raw_value = line[len(QR_LINE_PREFIX):].strip()
                    try:
                        value = json.loads(raw_value)
                    except ValueError:
                        value = raw_value.strip('"')
                    if isinstance(value, str) and value and value not in seen:
                        seen.add(value)
                        detected.append(value)
                        self.qr_detected.emit(value)
                    continue

                if line.startswith("{") and line.endswith("}"):
                    try:
                        parsed = json.loads(line)
                        if isinstance(parsed, dict) and "state" in parsed and "qr_codes" in parsed:
                            final_payload = parsed
                            continue
                    except ValueError:
                        pass

                if "失败" in line or "超时" in line or "异常" in line or "Error" in line:
                    last_error_line = line

                progress = self._estimate_progress(line)
                if progress is not None:
                    self.stage_changed.emit(*progress)

            try:
                exit_code = self._proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(self._proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                exit_code = self._proc.wait()
        finally:
            try:
                PREVIEW_SHM_PATH.unlink(missing_ok=True)
            except OSError:
                pass
            self._proc = None

        duration_s = time.monotonic() - started
        if final_payload is not None:
            state = str(final_payload.get("state", "failed"))
            reason = str(final_payload.get("reason", ""))
            codes = [str(v) for v in final_payload.get("qr_codes", detected)]
        elif self._cancelled or exit_code == 130:
            state = "cancelled"
            reason = "操作员手动停止"
            codes = detected
        elif exit_code == 0:
            state = "succeeded"
            reason = "扫描完成"
            codes = detected
        else:
            state = "failed"
            reason = last_error_line or f"扫描脚本异常退出（退出码 {exit_code}）"
            codes = detected

        if state == "succeeded":
            self.stage_changed.emit("扫描完成", 100)
        elif state == "cancelled":
            self.stage_changed.emit("扫描已停止", 0)
        else:
            self.stage_changed.emit(f"扫描失败：{reason}", 0)

        self.finished_result.emit({
            "column": self.column,
            "state": state,
            "codes": codes,
            "duration_s": duration_s,
            "reason": reason,
        })
