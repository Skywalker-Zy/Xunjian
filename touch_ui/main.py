#!/usr/bin/python3
"""Entry point for the 7-inch 1024x600 touchscreen QR inspection UI (touch_ui)."""

import argparse
import fcntl
import os
from pathlib import Path
import signal
import sys

# Ensure /home/achieving/robot_ws is on sys.path
WORKSPACE_DIR = Path(__file__).resolve().parent.parent
if str(WORKSPACE_DIR) not in sys.path:
    sys.path.insert(0, str(WORKSPACE_DIR))

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtWidgets import QApplication

from touch_ui.ui.main_window import TouchMainWindow


LOCK_PATH = Path("/tmp/touch_ui.lock")


def main(argv=None):
    parser = argparse.ArgumentParser(description="机柜巡检 7 寸触摸屏交互终端 (touch_ui)")
    parser.add_argument(
        "--windowed",
        action="store_true",
        help="以 1024x600 窗口模式运行（默认全屏显示）",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="无硬件模拟模式（测试界面、预览框、扫描流与历史管理）",
    )
    parser.add_argument(
        "--no-auto-hw",
        action="store_true",
        help="启动时不自动拉起 init_lift_gimbal.sh，改由界面手动点击初始化",
    )
    options = parser.parse_args(argv)

    # Single-instance guard (Python 3 opens files with O_CLOEXEC, so child processes won't inherit it)
    lock_file = LOCK_PATH.open("a+", encoding="utf-8")
    try:
        fcntl.flock(lock_file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print("touch_ui 已在运行中，跳过重复启动。", file=sys.stderr)
        lock_file.close()
        return 0

    lock_file.seek(0)
    lock_file.truncate()
    lock_file.write(f"{os.getpid()}\n")
    lock_file.flush()

    try:
        QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, False)
        app = QApplication(sys.argv)
        app.setApplicationName("touch_ui")

        window = TouchMainWindow(
            dry_run=options.dry_run,
            auto_hw=not options.no_auto_hw,
        )

        # Ensure SIGINT/SIGTERM from SSH (stop_touch_ui.sh) trigger clean closeEvent promptly
        def _handle_stop(_signum, _frame):
            window.close()
            app.quit()

        signal.signal(signal.SIGINT, _handle_stop)
        signal.signal(signal.SIGTERM, _handle_stop)

        # Let Python process Unix signals promptly while Qt event loop is idle
        sig_timer = QTimer()
        sig_timer.start(200)
        sig_timer.timeout.connect(lambda: None)

        if options.windowed:
            window.show()
        else:
            window.showFullScreen()

        return app.exec_()
    finally:
        try:
            lock_file.seek(0)
            lock_file.truncate()
            fcntl.flock(lock_file.fileno(), fcntl.LOCK_UN)
        except OSError:
            pass
        lock_file.close()


if __name__ == "__main__":
    sys.exit(main())
