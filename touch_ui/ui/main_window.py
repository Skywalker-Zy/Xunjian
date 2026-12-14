"""Main 1024x600 touchscreen window for cart-mounted QR cabinet inspection."""

from pathlib import Path
import time

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QColor, QFont
from PyQt5.QtWidgets import (
    QFrame,
    QHBoxLayout,
    QLabel,
    QListWidget,
    QListWidgetItem,
    QMainWindow,
    QProgressBar,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from ..core.camera_preview import CameraPreviewWorker
from ..core.hardware_manager import HardwareManager
from ..core.scan_runner import ScanRunner
from ..core.storage import StorageManager, qr_sort_key, split_qr_code
from .dialogs import ClearDataDialog, HistoryDialog, TouchConfirmDialog, enable_touch_scroll
from .preview_widget import CameraPreviewWidget
from .screensaver import DinoScreensaverDialog


QUICK_COLUMN_SLOTS = 6


class TouchMainWindow(QMainWindow):
    """7-inch 1024x600 touchscreen UI orchestrating live preview, scan_left_qr, and local history."""

    def __init__(self, dry_run: bool = False, auto_hw: bool = True, parent=None):
        super().__init__(parent)
        self.dry_run = dry_run
        self.auto_hw = auto_hw

        self.storage = StorageManager()
        self.hardware = HardwareManager(dry_run=dry_run, parent=self)
        self.camera = CameraPreviewWorker(dry_run=dry_run, parent=self)
        self.scan_runner = None

        self.current_column = 1
        self._live_codes = []
        self._scanning = False
        self._modal_open = False
        self._action_timestamps = {}

        self.setWindowTitle("机柜巡检触控终端 (touch_ui)")
        self.setFixedSize(1024, 600)

        self._load_theme()
        self._build_ui()
        self._wire_signals()

        self._refresh_column_view()
        self._refresh_history_count()
        self.camera.start()

        if self.auto_hw:
            # Delay slightly so the ROS monitor discovers already-running drivers first
            QTimer.singleShot(900, self._auto_start_hardware)

    def _load_theme(self):
        qss_path = Path(__file__).resolve().with_name("theme.qss")
        if qss_path.exists():
            self.setStyleSheet(qss_path.read_text(encoding="utf-8"))

    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(8, 6, 8, 6)
        root.setSpacing(6)

        # ---- Top Status Bar (50px) ----
        top_bar = QFrame()
        top_bar.setObjectName("TopBar")
        top_bar.setFixedHeight(50)
        top_layout = QHBoxLayout(top_bar)
        top_layout.setContentsMargins(10, 4, 10, 4)
        top_layout.setSpacing(8)

        self.pill_lift = QLabel("伸缩杆: 检测中")
        self.pill_lift.setObjectName("StatusPillWarn")
        top_layout.addWidget(self.pill_lift)

        self.pill_gimbal = QLabel("云台: 检测中")
        self.pill_gimbal.setObjectName("StatusPillWarn")
        top_layout.addWidget(self.pill_gimbal)

        self.pill_camera = QLabel("相机: 启动中")
        self.pill_camera.setObjectName("StatusPillWarn")
        top_layout.addWidget(self.pill_camera)

        top_layout.addStretch(1)

        self.btn_init_hw = QPushButton("初始化硬件")
        self.btn_init_hw.setObjectName("TopActionBtn")
        self.btn_init_hw.setMinimumHeight(38)
        self.btn_init_hw.clicked.connect(self._on_init_hardware_clicked)
        top_layout.addWidget(self.btn_init_hw)

        self.btn_park = QPushButton("复位收纳")
        self.btn_park.setObjectName("TopActionBtn")
        self.btn_park.setMinimumHeight(38)
        self.btn_park.clicked.connect(self._on_park_clicked)
        top_layout.addWidget(self.btn_park)

        self.btn_screensaver = QPushButton("屏保")
        self.btn_screensaver.setObjectName("TopActionBtn")
        self.btn_screensaver.setMinimumHeight(38)
        self.btn_screensaver.clicked.connect(self._open_screensaver)
        top_layout.addWidget(self.btn_screensaver)

        self.btn_history_top = QPushButton("历史查看")
        self.btn_history_top.setObjectName("TopActionBtn")
        self.btn_history_top.setMinimumHeight(38)
        self.btn_history_top.clicked.connect(self._open_history_dialog)
        top_layout.addWidget(self.btn_history_top)

        self.btn_clear_top = QPushButton("清除结果")
        self.btn_clear_top.setObjectName("TopActionBtn")
        self.btn_clear_top.setMinimumHeight(38)
        self.btn_clear_top.clicked.connect(self._open_clear_dialog)
        top_layout.addWidget(self.btn_clear_top)

        self.btn_exit = QPushButton("退出")
        self.btn_exit.setObjectName("TopDangerBtn")
        self.btn_exit.setMinimumHeight(38)
        self.btn_exit.clicked.connect(self._on_exit_clicked)
        top_layout.addWidget(self.btn_exit)

        root.addWidget(top_bar)

        # ---- Main Split Content ----
        body = QHBoxLayout()
        body.setSpacing(8)
        root.addLayout(body, 1)

        # Left Pane: Column selector + Live Preview + Progress + Primary Controls
        left_card = QFrame()
        left_card.setObjectName("Card")
        left_card.setFixedWidth(592)
        left_layout = QVBoxLayout(left_card)
        left_layout.setContentsMargins(10, 8, 10, 8)
        left_layout.setSpacing(7)

        # Column selector bar
        col_bar = QHBoxLayout()
        col_bar.setSpacing(6)

        self.btn_col_dec = QPushButton("−")
        self.btn_col_dec.setObjectName("StepBtn")
        self.btn_col_dec.setFixedSize(48, 44)
        self.btn_col_dec.clicked.connect(lambda: self._set_column(self.current_column - 1))
        col_bar.addWidget(self.btn_col_dec)

        self.lbl_column = QLabel("第 1 列")
        self.lbl_column.setObjectName("ColumnLabel")
        self.lbl_column.setAlignment(Qt.AlignCenter)
        self.lbl_column.setFixedSize(102, 44)
        col_bar.addWidget(self.lbl_column)

        self.btn_col_inc = QPushButton("＋")
        self.btn_col_inc.setObjectName("StepBtn")
        self.btn_col_inc.setFixedSize(48, 44)
        self.btn_col_inc.clicked.connect(lambda: self._set_column(self.current_column + 1))
        col_bar.addWidget(self.btn_col_inc)

        col_bar.addSpacing(4)

        self.quick_col_buttons = []
        for _ in range(QUICK_COLUMN_SLOTS):
            btn = QPushButton("1")
            btn.setObjectName("QuickColBtn")
            btn.setFixedHeight(44)
            btn.clicked.connect(self._on_quick_column_clicked)
            self.quick_col_buttons.append(btn)
            col_bar.addWidget(btn, 1)

        left_layout.addLayout(col_bar)

        # Live camera preview
        self.preview = CameraPreviewWidget()
        left_layout.addWidget(self.preview, 1)

        # Stage & Progress bar
        stage_row = QHBoxLayout()
        stage_row.setSpacing(8)
        self.lbl_stage = QLabel("待机 · 请将推车机柜对准中间参考区，点击开始扫描")
        self.lbl_stage.setObjectName("StageLabel")
        stage_row.addWidget(self.lbl_stage, 1)

        self.lbl_percent = QLabel("")
        self.lbl_percent.setStyleSheet("color: #38bdf8; font-size: 14px; font-weight: bold;")
        stage_row.addWidget(self.lbl_percent)
        left_layout.addLayout(stage_row)

        self.progress = QProgressBar()
        self.progress.setRange(0, 100)
        self.progress.setValue(0)
        self.progress.setFixedHeight(12)
        left_layout.addWidget(self.progress)

        # Primary big action bar
        action_row = QHBoxLayout()
        action_row.setSpacing(8)

        self.btn_start = QPushButton("▶  开始扫描第 1 列")
        self.btn_start.setObjectName("StartBtn")
        self.btn_start.setFixedHeight(64)
        self.btn_start.clicked.connect(self._on_start_scan)
        action_row.addWidget(self.btn_start, 3)

        self.btn_next = QPushButton("→ 下一列")
        self.btn_next.setObjectName("NextBtn")
        self.btn_next.setFixedHeight(64)
        self.btn_next.clicked.connect(lambda: self._set_column(self.current_column + 1))
        action_row.addWidget(self.btn_next, 1)

        self.btn_stop = QPushButton("■  紧急停止扫描")
        self.btn_stop.setObjectName("StopBtn")
        self.btn_stop.setFixedHeight(64)
        self.btn_stop.clicked.connect(self._on_stop_scan)
        self.btn_stop.hide()
        action_row.addWidget(self.btn_stop, 4)

        left_layout.addLayout(action_row)
        body.addWidget(left_card)

        # Right Pane: Live QR Results List + Column Quick Actions
        right_card = QFrame()
        right_card.setObjectName("Card")
        right_layout = QVBoxLayout(right_card)
        right_layout.setContentsMargins(10, 8, 10, 8)
        right_layout.setSpacing(7)

        res_header = QHBoxLayout()
        res_header.setSpacing(8)
        self.lbl_result_title = QLabel("第 1 列结果")
        self.lbl_result_title.setStyleSheet("font-size: 18px; font-weight: bold; color: #f8fafc;")
        res_header.addWidget(self.lbl_result_title)

        res_header.addStretch(1)

        self.lbl_live_tag = QLabel("暂无数据")
        self.lbl_live_tag.setStyleSheet("font-size: 13px; color: #94a3b8; font-weight: bold;")
        res_header.addWidget(self.lbl_live_tag)

        self.lbl_count = QLabel("共 0 个")
        self.lbl_count.setObjectName("CountBadge")
        res_header.addWidget(self.lbl_count)
        right_layout.addLayout(res_header)

        self.qr_list = QListWidget()
        enable_touch_scroll(self.qr_list)
        right_layout.addWidget(self.qr_list, 1)

        # Bottom right action buttons
        right_btns = QHBoxLayout()
        right_btns.setSpacing(8)

        self.btn_rescan = QPushButton("↺ 重扫本列")
        self.btn_rescan.setFixedHeight(50)
        self.btn_rescan.clicked.connect(self._on_rescan_column)
        right_btns.addWidget(self.btn_rescan, 1)

        self.btn_clear_cur = QPushButton("清除本列")
        self.btn_clear_cur.setFixedHeight(50)
        self.btn_clear_cur.clicked.connect(self._on_clear_current_column)
        right_btns.addWidget(self.btn_clear_cur, 1)

        self.btn_history_bottom = QPushButton("历史 (0)")
        self.btn_history_bottom.setFixedHeight(50)
        self.btn_history_bottom.clicked.connect(self._open_history_dialog)
        right_btns.addWidget(self.btn_history_bottom, 1)

        right_layout.addLayout(right_btns)
        body.addWidget(right_card, 1)

    def _wire_signals(self):
        self.camera.frame_ready.connect(self.preview.update_frame)
        self.camera.status_changed.connect(self._on_camera_status)
        self.hardware.telemetry_updated.connect(self._on_telemetry)
        self.hardware.driver_state_changed.connect(self._on_driver_state)
        self.hardware.log_message.connect(self._on_hw_log)

    def _auto_start_hardware(self):
        if self.dry_run:
            self.hardware.start_drivers()
            return
        if not self.hardware.is_ready():
            self.hardware.start_drivers()

    @staticmethod
    def _set_pill(label: QLabel, text: str, style_name: str):
        label.setText(text)
        if label.objectName() != style_name:
            label.setObjectName(style_name)
            label.style().unpolish(label)
            label.style().polish(label)
        label.adjustSize()

    def _on_camera_status(self, text: str, ok: bool):
        self.preview.set_camera_status(text, ok)
        short = text if len(text) <= 10 else text[:10] + "…"
        self._set_pill(self.pill_camera, f"相机: {short}", "StatusPillOk" if ok else "StatusPillWarn")

    def _on_telemetry(self, data: dict):
        if data.get("lift_online"):
            h = data.get("lift_height")
            h_txt = f"{h:.2f}m" if h is not None else "在线"
            self._set_pill(self.pill_lift, f"伸缩杆: {h_txt}", "StatusPillOk")
        elif data.get("lift_error"):
            self._set_pill(self.pill_lift, "伸缩杆: 异常", "StatusPillErr")
        else:
            self._set_pill(self.pill_lift, "伸缩杆: 未就绪", "StatusPillWarn")

        if data.get("gimbal_online"):
            yaw = data.get("gimbal_yaw")
            pitch = data.get("gimbal_pitch")
            if yaw is not None and pitch is not None:
                g_txt = f"{yaw:.0f}°/{pitch:.0f}°"
            else:
                g_txt = "在线"
            self._set_pill(self.pill_gimbal, f"云台: {g_txt}", "StatusPillOk")
        elif data.get("gimbal_error"):
            self._set_pill(self.pill_gimbal, "云台: 异常", "StatusPillErr")
        else:
            self._set_pill(self.pill_gimbal, "云台: 未就绪", "StatusPillWarn")

    def _on_driver_state(self, text: str):
        if not self._scanning:
            self.lbl_stage.setText(text)

    def _on_hw_log(self, line: str):
        if "失败" in line or "Error" in line or "异常" in line:
            if not self._scanning:
                self.lbl_stage.setText(line[:42])

    def _set_column(self, column: int):
        if self._scanning:
            return
        column = max(1, int(column))
        self.current_column = column
        self._refresh_column_view()

    def _on_quick_column_clicked(self):
        btn = self.sender()
        if btn is not None and not self._scanning:
            col = btn.property("col_num")
            if col:
                self._set_column(int(col))

    def _refresh_column_view(self):
        columns = self.storage.load_columns()
        codes = list(columns.get(str(self.current_column), []))
        self._live_codes = codes

        self.lbl_column.setText(f"第 {self.current_column} 列")
        self.btn_start.setText(f"▶  开始扫描第 {self.current_column} 列")
        self.lbl_result_title.setText(f"第 {self.current_column} 列结果")
        self.btn_col_dec.setEnabled(not self._scanning and self.current_column > 1)

        # Sliding window of 6 quick column buttons centered near current_column
        start_col = max(1, self.current_column - 2)
        for idx, btn in enumerate(self.quick_col_buttons):
            c = start_col + idx
            c_codes = columns.get(str(c), [])
            scanned = len(c_codes) > 0
            selected = c == self.current_column
            btn.setProperty("col_num", c)
            btn.setProperty("selected", "true" if selected else "false")
            btn.setProperty("scanned", "true" if scanned else "false")
            btn.setText(f"{c}✓" if scanned else str(c))
            btn.style().unpolish(btn)
            btn.style().polish(btn)

        self._render_qr_list(codes, live=False)

    def _refresh_history_count(self):
        count = len(self.storage.load_history())
        self.btn_history_bottom.setText(f"历史 ({count})")

    def _render_qr_list(self, codes: list, live: bool, highlight_code: str = ""):
        self.qr_list.clear()
        ordered = codes if live else sorted(codes, key=qr_sort_key)
        mono = QFont("Noto Sans Mono CJK SC", 15, QFont.Bold)

        for idx, code in enumerate(ordered, 1):
            slot, val = split_qr_code(code)
            prefix = "★ " if code == highlight_code else ""
            item = QListWidgetItem(f"{prefix}{idx:02d}.   #{slot:<3}    {val}")
            item.setFont(mono)
            if code == highlight_code:
                item.setForeground(QColor("#4ade80"))
            self.qr_list.addItem(item)

        if ordered and live:
            self.qr_list.scrollToBottom()

        count = len(ordered)
        self.lbl_count.setText(f"共 {count} 个")
        badge_name = "CountBadgeActive" if count > 0 else "CountBadge"
        if self.lbl_count.objectName() != badge_name:
            self.lbl_count.setObjectName(badge_name)
            self.lbl_count.style().unpolish(self.lbl_count)
            self.lbl_count.style().polish(self.lbl_count)

        if live:
            self.lbl_live_tag.setText("● 实时识别中")
            self.lbl_live_tag.setStyleSheet("font-size: 13px; color: #4ade80; font-weight: bold;")
        elif count > 0:
            self.lbl_live_tag.setText("已保存")
            self.lbl_live_tag.setStyleSheet("font-size: 13px; color: #38bdf8; font-weight: bold;")
        else:
            self.lbl_live_tag.setText("暂无数据")
            self.lbl_live_tag.setStyleSheet("font-size: 13px; color: #94a3b8; font-weight: bold;")

    def _set_scanning_ui(self, active: bool):
        self._scanning = active
        self.preview.set_scanning(active)

        self.btn_start.setVisible(not active)
        self.btn_next.setVisible(not active)
        self.btn_stop.setVisible(active)
        self.btn_stop.setEnabled(active)
        self.btn_stop.setText("■  紧急停止扫描")

        for w in (
            self.btn_col_dec,
            self.btn_col_inc,
            self.btn_rescan,
            self.btn_clear_cur,
            self.btn_clear_top,
            self.btn_history_top,
            self.btn_history_bottom,
            self.btn_init_hw,
            self.btn_park,
            self.btn_screensaver,
            *self.quick_col_buttons,
        ):
            w.setEnabled(not active)
        if not active:
            self.btn_col_dec.setEnabled(self.current_column > 1)

    def _allow_action(self, key: str, cooldown_s: float = 0.35) -> bool:
        now = time.monotonic()
        if now - self._action_timestamps.get(key, 0.0) < cooldown_s:
            return False
        self._action_timestamps[key] = now
        return True

    def _run_modal(self, dialog):
        if self._modal_open:
            dialog.deleteLater()
            return None
        self._modal_open = True
        try:
            return dialog.exec_()
        finally:
            self._modal_open = False
            dialog.deleteLater()

    def _on_start_scan(self):
        if self._scanning or not self._allow_action("start_scan", 0.5):
            return
        if not self.dry_run and not self.hardware.is_ready():
            dlg = TouchConfirmDialog(
                "硬件未就绪",
                "伸缩杆或云台驱动尚未就绪。\n是否立即启动硬件初始化（自动回零）？",
                confirm_text="立即初始化",
                danger=False,
                parent=self,
            )
            if self._run_modal(dlg) == TouchConfirmDialog.Accepted:
                self.hardware.start_drivers()
            return
        self._begin_scan()

    def _on_rescan_column(self):
        if self._scanning or not self._allow_action("rescan", 0.4):
            return
        existing = self.storage.get_column(self.current_column)
        if existing:
            dlg = TouchConfirmDialog(
                f"重扫第 {self.current_column} 列",
                f"第 {self.current_column} 列已有 {len(existing)} 个结果。\n重新扫描将覆盖本列当前数据（旧记录仍保留在历史中），确定继续？",
                confirm_text="开始重扫",
                danger=False,
                parent=self,
            )
            if self._run_modal(dlg) != TouchConfirmDialog.Accepted:
                return
        self._on_start_scan()

    def _begin_scan(self):
        self._live_codes = []
        self._render_qr_list([], live=True)
        self.progress.setValue(0)
        self.lbl_percent.setText("0%")
        self.lbl_stage.setText("正在切换相机至 4K 扫码模式...")
        self._set_scanning_ui(True)

        # Release /dev/video0 cleanly before spawning run_scan_left_qr.sh
        released = self.camera.enter_scan_mode(wait_timeout_s=4.0)
        if not released:
            self.lbl_stage.setText("警告：相机切换较慢，继续尝试启动扫描...")

        self.scan_runner = ScanRunner(self.current_column, dry_run=self.dry_run, parent=self)
        self.scan_runner.qr_detected.connect(self._on_qr_detected)
        self.scan_runner.stage_changed.connect(self._on_scan_stage)
        self.scan_runner.finished_result.connect(self._on_scan_finished)
        self.scan_runner.start()

    def _on_qr_detected(self, code: str):
        if code not in self._live_codes:
            self._live_codes.append(code)
            self._render_qr_list(self._live_codes, live=True, highlight_code=code)

    def _on_scan_stage(self, text: str, pct: int):
        self.lbl_stage.setText(text)
        self.progress.setValue(max(0, min(100, pct)))
        self.lbl_percent.setText(f"{pct}%" if pct > 0 else "")

    def _on_stop_scan(self):
        if self.scan_runner is not None and self.scan_runner.isRunning():
            self.btn_stop.setEnabled(False)
            self.btn_stop.setText("正在安全停止并释放相机...")
            self.lbl_stage.setText("正在停止扫描，请稍候...")
            self.scan_runner.request_stop()

    def _on_scan_finished(self, result: dict):
        col = int(result.get("column", self.current_column))
        state = result.get("state", "failed")
        codes = list(result.get("codes", []))
        duration_s = float(result.get("duration_s", 0.0))
        reason = str(result.get("reason", ""))

        # In dry-run mode, persist mock codes to qr_codes.json too so UI flow matches real mode
        if self.dry_run and (codes or state == "succeeded"):
            self.storage.set_column(col, codes)

        # Also merge with whatever camera/scan_qr.py persisted on disk
        saved_codes = self.storage.get_column(col)
        final_codes = saved_codes if saved_codes else codes

        self.storage.append_history(
            column=col,
            state=state,
            codes=final_codes,
            duration_s=duration_s,
            reason=reason,
        )

        finished_runner = self.scan_runner
        self.scan_runner = None
        if finished_runner is not None:
            finished_runner.deleteLater()
        self._set_scanning_ui(False)
        self.camera.enter_direct_mode()
        self._refresh_column_view()
        self._refresh_history_count()

        if state == "succeeded":
            self.progress.setValue(100)
            self.lbl_percent.setText("100%")
            self.lbl_stage.setText(f"第 {col} 列扫描完成 · 共识别 {len(final_codes)} 个（耗时 {duration_s:.1f}s）")
        elif state == "cancelled":
            self.progress.setValue(0)
            self.lbl_percent.setText("")
            self.lbl_stage.setText(f"第 {col} 列扫描已中止 · 已保留 {len(final_codes)} 个")
        else:
            self.progress.setValue(0)
            self.lbl_percent.setText("")
            self.lbl_stage.setText(f"扫描失败：{reason[:36]}")

    def _on_init_hardware_clicked(self):
        if self._scanning or not self._allow_action("init_hw", 0.6):
            return
        if self.hardware.is_ready():
            dlg = TouchConfirmDialog(
                "重启硬件驱动",
                "当前伸缩杆和云台在线，确认重新启动并重新回零吗？",
                confirm_text="重启回零",
                danger=False,
                parent=self,
            )
            if self._run_modal(dlg) == TouchConfirmDialog.Accepted:
                self.hardware.restart_drivers()
        else:
            self.hardware.start_drivers()

    def _on_park_clicked(self):
        if self._scanning or not self._allow_action("park", 1.0):
            return
        if not self.hardware.is_ready():
            self.lbl_stage.setText("硬件未就绪，无法复位收纳")
            return
        self.hardware.park_hardware()
        self.lbl_stage.setText("已发送复位收纳指令（伸缩杆降到底，云台归中 0°/0°）")

    def _on_clear_current_column(self):
        if self._scanning or not self._allow_action("clear_cur", 0.35):
            return
        codes = self.storage.get_column(self.current_column)
        if not codes:
            self.lbl_stage.setText(f"第 {self.current_column} 列当前无数据")
            return
        dlg = TouchConfirmDialog(
            f"清除第 {self.current_column} 列",
            f"确认清除第 {self.current_column} 列已保存的 {len(codes)} 个二维码结果吗？",
            confirm_text="确认清除",
            danger=True,
            parent=self,
        )
        if self._run_modal(dlg) == TouchConfirmDialog.Accepted:
            self.storage.clear_column(self.current_column)
            self._refresh_column_view()
            self.lbl_stage.setText(f"已清除第 {self.current_column} 列结果")

    def _open_history_dialog(self):
        if self._scanning or self._modal_open or not self._allow_action("history", 0.35):
            return
        dlg = HistoryDialog(self.storage, parent=self)
        self._run_modal(dlg)
        if dlg.selected_column_to_jump is not None:
            self.current_column = dlg.selected_column_to_jump
        if dlg.data_changed or dlg.selected_column_to_jump is not None:
            self._refresh_column_view()
            self._refresh_history_count()

    def _open_clear_dialog(self):
        if self._scanning or self._modal_open or not self._allow_action("clear_dlg", 0.35):
            return
        dlg = ClearDataDialog(self.current_column, self.storage, parent=self)
        if self._run_modal(dlg) == ClearDataDialog.Accepted:
            self._refresh_column_view()
            self._refresh_history_count()
            if dlg.action_taken:
                self.lbl_stage.setText(dlg.action_taken)

    def _open_screensaver(self):
        if self._scanning or self._modal_open or not self._allow_action("screensaver", 0.5):
            return
        # Pause live camera while screensaver runs to keep Orin & camera cool
        self.camera.pause_preview()
        dlg = DinoScreensaverDialog(fullscreen=self.isFullScreen(), parent=self)
        self._run_modal(dlg)
        self.camera.enter_direct_mode()

    def _on_exit_clicked(self):
        if self._modal_open or not self._allow_action("exit", 0.35):
            return
        msg = "当前正在扫描，退出将中止扫描并关闭本程序管理的外设节点，确定退出吗？" if self._scanning else "确认退出触控扫描界面吗？"
        dlg = TouchConfirmDialog("退出程序", msg, confirm_text="确认退出", danger=True, parent=self)
        if self._run_modal(dlg) == TouchConfirmDialog.Accepted:
            self.close()

    def closeEvent(self, event):
        if self.scan_runner is not None and self.scan_runner.isRunning():
            self.scan_runner.request_stop()
            self.scan_runner.wait(5000)
        self.camera.stop()
        self.hardware.shutdown()
        super().closeEvent(event)
