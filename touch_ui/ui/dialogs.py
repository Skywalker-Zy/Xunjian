"""Touch-friendly confirmation, history viewer, and clear-data dialogs."""

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QDialog,
    QFrame,
    QHBoxLayout,
    QLabel,
    QListWidget,
    QListWidgetItem,
    QPushButton,
    QScroller,
    QTabWidget,
    QVBoxLayout,
    QWidget,
)

from ..core.storage import StorageManager, split_qr_code


def enable_touch_scroll(widget):
    QScroller.grabGesture(widget.viewport(), QScroller.LeftMouseButtonGesture)


class TouchConfirmDialog(QDialog):
    """Large-button confirmation dialog to prevent accidental taps on 7-inch screens."""

    def __init__(self, title: str, message: str, confirm_text: str = "确认", danger: bool = False, parent=None):
        super().__init__(parent)
        self.setModal(True)
        self.setWindowFlags(Qt.Dialog | Qt.FramelessWindowHint)
        self.setFixedSize(480, 240)

        outer = QVBoxLayout(self)
        outer.setContentsMargins(0, 0, 0, 0)

        card = QFrame()
        card.setObjectName("Card")
        card.setStyleSheet("QFrame#Card { border: 2px solid #3b82f6; }")
        outer.addWidget(card)

        layout = QVBoxLayout(card)
        layout.setContentsMargins(22, 18, 22, 18)
        layout.setSpacing(14)

        lbl_title = QLabel(title)
        lbl_title.setStyleSheet("font-size: 20px; font-weight: bold; color: #f8fafc;")
        layout.addWidget(lbl_title)

        lbl_msg = QLabel(message)
        lbl_msg.setWordWrap(True)
        lbl_msg.setStyleSheet("font-size: 15px; color: #cbd5e1;")
        layout.addWidget(lbl_msg, 1)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(14)

        btn_cancel = QPushButton("取消")
        btn_cancel.setMinimumHeight(54)
        btn_cancel.clicked.connect(self.reject)
        btn_row.addWidget(btn_cancel, 1)

        btn_ok = QPushButton(confirm_text)
        btn_ok.setMinimumHeight(54)
        btn_ok.setObjectName("DangerBtn" if danger else "NextBtn")
        btn_ok.clicked.connect(self.accept)
        btn_row.addWidget(btn_ok, 1)

        layout.addLayout(btn_row)


class HistoryDialog(QDialog):
    """Touchscreen dialog to inspect scan history records and saved columns in qr_codes.json."""

    def __init__(self, storage: StorageManager, parent=None):
        super().__init__(parent)
        self.storage = storage
        self.selected_column_to_jump = None
        self.data_changed = False
        self._records = []
        self._columns = {}

        self.setModal(True)
        self.setWindowFlags(Qt.Dialog | Qt.FramelessWindowHint)
        self.setFixedSize(960, 550)

        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)

        card = QFrame()
        card.setObjectName("Card")
        card.setStyleSheet("QFrame#Card { border: 2px solid #33486b; }")
        root.addWidget(card)

        layout = QVBoxLayout(card)
        layout.setContentsMargins(14, 12, 14, 12)
        layout.setSpacing(10)

        # Header
        header = QHBoxLayout()
        title = QLabel("历史记录与各列存档")
        title.setStyleSheet("font-size: 20px; font-weight: bold; color: #f8fafc;")
        header.addWidget(title)
        header.addStretch(1)

        btn_close = QPushButton("✕ 关闭")
        btn_close.setMinimumSize(110, 44)
        btn_close.clicked.connect(self.accept)
        header.addWidget(btn_close)
        layout.addLayout(header)

        # Tabs
        self.tabs = QTabWidget()
        layout.addWidget(self.tabs, 1)

        self._build_history_tab()
        self._build_columns_tab()
        self._refresh_all()

    def _build_history_tab(self):
        tab = QWidget()
        row = QHBoxLayout(tab)
        row.setContentsMargins(10, 10, 10, 10)
        row.setSpacing(12)

        # Left list of history entries
        left = QVBoxLayout()
        left.setSpacing(8)
        self.history_list = QListWidget()
        enable_touch_scroll(self.history_list)
        self.history_list.currentRowChanged.connect(self._on_history_selected)
        left.addWidget(self.history_list, 1)

        left_btns = QHBoxLayout()
        left_btns.setSpacing(8)
        self.btn_del_record = QPushButton("删除选中记录")
        self.btn_del_record.setMinimumHeight(46)
        self.btn_del_record.clicked.connect(self._delete_selected_history)
        left_btns.addWidget(self.btn_del_record, 1)

        self.btn_clear_history = QPushButton("清空全部历史")
        self.btn_clear_history.setObjectName("DangerBtn")
        self.btn_clear_history.setMinimumHeight(46)
        self.btn_clear_history.clicked.connect(self._clear_all_history)
        left_btns.addWidget(self.btn_clear_history, 1)
        left.addLayout(left_btns)
        row.addLayout(left, 5)

        # Right details of selected history entry
        right = QVBoxLayout()
        right.setSpacing(8)
        self.history_meta = QLabel("点击左侧记录查看详细二维码列表")
        self.history_meta.setWordWrap(True)
        self.history_meta.setStyleSheet(
            "background-color: #0f1726; border: 1px solid #24324a; border-radius: 7px; "
            "padding: 8px 10px; font-size: 14px; color: #cbd5e1;"
        )
        right.addWidget(self.history_meta)

        self.history_codes_list = QListWidget()
        enable_touch_scroll(self.history_codes_list)
        right.addWidget(self.history_codes_list, 1)
        row.addLayout(right, 4)

        self.tabs.addTab(tab, "历史扫描记录")

    def _build_columns_tab(self):
        tab = QWidget()
        row = QHBoxLayout(tab)
        row.setContentsMargins(10, 10, 10, 10)
        row.setSpacing(12)

        left = QVBoxLayout()
        left.setSpacing(8)
        self.columns_list = QListWidget()
        enable_touch_scroll(self.columns_list)
        self.columns_list.currentRowChanged.connect(self._on_column_selected)
        left.addWidget(self.columns_list, 1)

        left_btns = QHBoxLayout()
        left_btns.setSpacing(8)
        self.btn_clear_col = QPushButton("清除选中列")
        self.btn_clear_col.setMinimumHeight(46)
        self.btn_clear_col.clicked.connect(self._clear_selected_column)
        left_btns.addWidget(self.btn_clear_col, 1)

        self.btn_clear_all_cols = QPushButton("清空全部列")
        self.btn_clear_all_cols.setObjectName("DangerBtn")
        self.btn_clear_all_cols.setMinimumHeight(46)
        self.btn_clear_all_cols.clicked.connect(self._clear_all_columns)
        left_btns.addWidget(self.btn_clear_all_cols, 1)
        left.addLayout(left_btns)
        row.addLayout(left, 4)

        right = QVBoxLayout()
        right.setSpacing(8)
        self.col_meta = QLabel("点击左侧列查看已保存二维码")
        self.col_meta.setStyleSheet(
            "background-color: #0f1726; border: 1px solid #24324a; border-radius: 7px; "
            "padding: 8px 10px; font-size: 14px; color: #cbd5e1;"
        )
        right.addWidget(self.col_meta)

        self.col_codes_list = QListWidget()
        enable_touch_scroll(self.col_codes_list)
        right.addWidget(self.col_codes_list, 1)

        self.btn_jump_col = QPushButton("切到该列继续扫描")
        self.btn_jump_col.setObjectName("NextBtn")
        self.btn_jump_col.setMinimumHeight(46)
        self.btn_jump_col.clicked.connect(self._jump_to_selected_column)
        right.addWidget(self.btn_jump_col)
        row.addLayout(right, 5)

        self.tabs.addTab(tab, "当前各列存档")

    def _refresh_all(self):
        self._records = self.storage.load_history()
        self._columns = self.storage.load_columns()

        self.tabs.setTabText(0, f"历史扫描记录 ({len(self._records)})")
        self.tabs.setTabText(1, f"当前各列存档 ({len(self._columns)} 列)")

        state_map = {"succeeded": "成功", "cancelled": "已中止", "failed": "失败"}

        self.history_list.clear()
        for rec in self._records:
            st = state_map.get(rec.get("state", ""), rec.get("state", ""))
            text = (
                f"{rec.get('timestamp', '')}   |   第 {rec.get('column', '?')} 列\n"
                f"状态: {st}    数量: {rec.get('count', 0)} 个    耗时: {rec.get('duration_s', 0)} s"
            )
            item = QListWidgetItem(text)
            self.history_list.addItem(item)
        if self._records:
            self.history_list.setCurrentRow(0)
        else:
            self.history_meta.setText("暂无历史扫描记录")
            self.history_codes_list.clear()

        self.columns_list.clear()
        self._column_keys = list(self._columns.keys())
        for key in self._column_keys:
            codes = self._columns[key]
            item = QListWidgetItem(f"第 {key} 列     ·     共 {len(codes)} 个二维码")
            self.columns_list.addItem(item)
        if self._column_keys:
            self.columns_list.setCurrentRow(0)
        else:
            self.col_meta.setText("qr_codes.json 中暂无已保存列")
            self.col_codes_list.clear()

        self.btn_del_record.setEnabled(bool(self._records))
        self.btn_clear_history.setEnabled(bool(self._records))
        self.btn_clear_col.setEnabled(bool(self._column_keys))
        self.btn_clear_all_cols.setEnabled(bool(self._column_keys))
        self.btn_jump_col.setEnabled(bool(self._column_keys))

    def _on_history_selected(self, row: int):
        self.history_codes_list.clear()
        if row < 0 or row >= len(self._records):
            return
        rec = self._records[row]
        reason = rec.get("reason") or "-"
        self.history_meta.setText(
            f"第 {rec.get('column')} 列  ·  {rec.get('timestamp')}  ·  共 {rec.get('count', 0)} 个\n"
            f"备注：{reason}"
        )
        for idx, code in enumerate(rec.get("codes", []), 1):
            slot, val = split_qr_code(code)
            self.history_codes_list.addItem(f"{idx:02d}.   #{slot:<3}   {val}")

    def _on_column_selected(self, row: int):
        self.col_codes_list.clear()
        if row < 0 or row >= len(self._column_keys):
            return
        key = self._column_keys[row]
        codes = self._columns.get(key, [])
        self.col_meta.setText(f"第 {key} 列最新存档（camera/qr_codes.json） · 共 {len(codes)} 个")
        for idx, code in enumerate(codes, 1):
            slot, val = split_qr_code(code)
            self.col_codes_list.addItem(f"{idx:02d}.   #{slot:<3}   {val}")

    def _confirm(self, title: str, msg: str, confirm_text: str = "确认") -> bool:
        dlg = TouchConfirmDialog(title, msg, confirm_text=confirm_text, danger=True, parent=self)
        try:
            return dlg.exec_() == QDialog.Accepted
        finally:
            dlg.deleteLater()

    def _delete_selected_history(self):
        row = self.history_list.currentRow()
        if row < 0 or row >= len(self._records):
            return
        rec = self._records[row]
        if self._confirm(
            "删除历史记录",
            f"确认删除 {rec.get('timestamp')}（第 {rec.get('column')} 列）的记录吗？",
            confirm_text="确认删除",
        ):
            self.storage.delete_history(rec.get("id", ""))
            self.data_changed = True
            self._refresh_all()

    def _clear_all_history(self):
        if self._confirm(
            "清空全部历史",
            "确认清空全部历史扫描记录吗？（不影响当前 qr_codes.json 中的各列最新存档）",
            confirm_text="确认清空",
        ):
            self.storage.clear_history()
            self.data_changed = True
            self._refresh_all()

    def _clear_selected_column(self):
        row = self.columns_list.currentRow()
        if row < 0 or row >= len(self._column_keys):
            return
        key = self._column_keys[row]
        if self._confirm(
            f"清除第 {key} 列",
            f"确认清除 camera/qr_codes.json 中第 {key} 列的数据吗？",
            confirm_text="确认清除",
        ):
            self.storage.clear_column(int(key))
            self.data_changed = True
            self._refresh_all()

    def _clear_all_columns(self):
        if self._confirm(
            "清空全部列存档",
            "确认清空 camera/qr_codes.json 中的所有列数据吗？",
            confirm_text="确认清空",
        ):
            self.storage.clear_all_columns()
            self.data_changed = True
            self._refresh_all()

    def _jump_to_selected_column(self):
        row = self.columns_list.currentRow()
        if row < 0 or row >= len(self._column_keys):
            return
        self.selected_column_to_jump = int(self._column_keys[row])
        self.accept()


class ClearDataDialog(QDialog):
    """Dedicated clear-results sheet with two-step safety confirmation."""

    def __init__(self, current_column: int, storage: StorageManager, parent=None):
        super().__init__(parent)
        self.current_column = current_column
        self.storage = storage
        self.action_taken = ""

        self.setModal(True)
        self.setWindowFlags(Qt.Dialog | Qt.FramelessWindowHint)
        self.setFixedSize(560, 410)

        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)

        card = QFrame()
        card.setObjectName("Card")
        card.setStyleSheet("QFrame#Card { border: 2px solid #ef4444; }")
        root.addWidget(card)

        layout = QVBoxLayout(card)
        layout.setContentsMargins(20, 16, 20, 16)
        layout.setSpacing(12)

        header = QHBoxLayout()
        title = QLabel("清除本地扫描结果")
        title.setStyleSheet("font-size: 20px; font-weight: bold; color: #f8fafc;")
        header.addWidget(title)
        header.addStretch(1)
        btn_close = QPushButton("取消")
        btn_close.setMinimumSize(96, 42)
        btn_close.clicked.connect(self.reject)
        header.addWidget(btn_close)
        layout.addLayout(header)

        btn_cur = QPushButton(f"清除当前列（第 {current_column} 列）结果")
        btn_cur.setMinimumHeight(60)
        btn_cur.clicked.connect(self._clear_current)
        layout.addWidget(btn_cur)

        btn_cols = QPushButton("清空全部各列存档（camera/qr_codes.json）")
        btn_cols.setMinimumHeight(60)
        btn_cols.clicked.connect(self._clear_columns)
        layout.addWidget(btn_cols)

        btn_hist = QPushButton("清空历史扫描记录（touch_ui/data/history.json）")
        btn_hist.setMinimumHeight(60)
        btn_hist.clicked.connect(self._clear_history)
        layout.addWidget(btn_hist)

        btn_all = QPushButton("一键全部清空（各列存档 + 历史记录）")
        btn_all.setObjectName("DangerBtn")
        btn_all.setMinimumHeight(64)
        btn_all.clicked.connect(self._clear_all)
        layout.addWidget(btn_all)

    def _confirm(self, title: str, msg: str) -> bool:
        dlg = TouchConfirmDialog(title, msg, confirm_text="确认清除", danger=True, parent=self)
        try:
            return dlg.exec_() == QDialog.Accepted
        finally:
            dlg.deleteLater()

    def _clear_current(self):
        if self._confirm(
            f"清除第 {self.current_column} 列",
            f"确定清除第 {self.current_column} 列已保存的二维码数据吗？",
        ):
            self.storage.clear_column(self.current_column)
            self.action_taken = f"已清除第 {self.current_column} 列数据"
            self.accept()

    def _clear_columns(self):
        if self._confirm(
            "清空全部各列存档",
            "确定清空 camera/qr_codes.json 中所有列的数据吗？",
        ):
            self.storage.clear_all_columns()
            self.action_taken = "已清空全部各列存档"
            self.accept()

    def _clear_history(self):
        if self._confirm(
            "清空全部历史记录",
            "确定清空所有历史扫描记录吗？",
        ):
            self.storage.clear_history()
            self.action_taken = "已清空历史扫描记录"
            self.accept()

    def _clear_all(self):
        if self._confirm(
            "一键全部清空",
            "确定同时清空所有列存档和全部历史扫描记录吗？此操作不可撤销。",
        ):
            self.storage.clear_all()
            self.action_taken = "已清空全部列存档与历史记录"
            self.accept()
