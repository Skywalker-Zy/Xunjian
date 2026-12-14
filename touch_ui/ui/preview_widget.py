"""Live camera preview widget with 28%-72% horizontal QR alignment guide overlay."""

from PyQt5.QtCore import QRect, Qt
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen
from PyQt5.QtWidgets import QWidget


# Must match HORIZONTAL_EDGE_MARGIN in camera/scan_qr.py
HORIZONTAL_EDGE_MARGIN = 0.28


class CameraPreviewWidget(QWidget):
    """Paints live camera frames and draws the active horizontal QR scan zone."""

    def __init__(self, parent=None):
        super().__init__(parent)
        self._frame = None
        self._scanning = False
        self._status_text = "等待相机画面..."
        self._status_ok = False
        self.setMinimumSize(480, 270)

    def update_frame(self, image: QImage):
        self._frame = image
        self.update()

    def set_scanning(self, scanning: bool):
        self._scanning = scanning
        self.update()

    def set_camera_status(self, text: str, ok: bool):
        self._status_text = text
        self._status_ok = ok
        self.update()

    def paintEvent(self, _event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        painter.setRenderHint(QPainter.SmoothPixmapTransform)

        outer = self.rect()
        painter.fillRect(outer, QColor("#090e17"))

        if self._frame is not None and not self._frame.isNull():
            scaled = self._frame.scaled(
                outer.size(), Qt.KeepAspectRatio, Qt.FastTransformation
            )
            x = (outer.width() - scaled.width()) // 2
            y = (outer.height() - scaled.height()) // 2
            target = QRect(x, y, scaled.width(), scaled.height())
            painter.drawImage(target, scaled)
            self._draw_alignment_overlay(painter, target)
        else:
            painter.setPen(QColor("#64748b"))
            painter.setFont(QFont("Noto Sans CJK SC", 15, QFont.Bold))
            painter.drawText(outer, Qt.AlignCenter, self._status_text)

        self._draw_status_badge(painter, outer)

        # Subtle outer border
        border_color = QColor("#22c55e") if self._scanning else QColor("#2a3d5c")
        painter.setPen(QPen(border_color, 2))
        painter.setBrush(Qt.NoBrush)
        painter.drawRoundedRect(outer.adjusted(1, 1, -1, -1), 8, 8)
        painter.end()

    def _draw_alignment_overlay(self, painter: QPainter, rect: QRect):
        margin_px = int(rect.width() * HORIZONTAL_EDGE_MARGIN)
        left_x = rect.left() + margin_px
        right_x = rect.right() - margin_px

        # Dimmed outside wings so the valid center scan column pops out clearly
        wing_color = QColor(5, 10, 18, 125)
        painter.fillRect(QRect(rect.left(), rect.top(), margin_px, rect.height()), wing_color)
        painter.fillRect(
            QRect(right_x, rect.top(), rect.right() - right_x + 1, rect.height()),
            wing_color,
        )

        guide_color = QColor("#22c55e") if self._scanning else QColor("#38bdf8")

        # Dashed vertical boundary lines at 28% and 72%
        dash_pen = QPen(guide_color, 2, Qt.DashLine)
        painter.setPen(dash_pen)
        painter.drawLine(left_x, rect.top() + 2, left_x, rect.bottom() - 2)
        painter.drawLine(right_x, rect.top() + 2, right_x, rect.bottom() - 2)

        # Solid corner brackets inside the scan band
        bracket_len = 22
        solid_pen = QPen(guide_color, 3)
        painter.setPen(solid_pen)
        t, b = rect.top() + 6, rect.bottom() - 6
        # Top-left & top-right
        painter.drawLine(left_x, t, left_x + bracket_len, t)
        painter.drawLine(left_x, t, left_x, t + bracket_len)
        painter.drawLine(right_x, t, right_x - bracket_len, t)
        painter.drawLine(right_x, t, right_x, t + bracket_len)
        # Bottom-left & bottom-right
        painter.drawLine(left_x, b, left_x + bracket_len, b)
        painter.drawLine(left_x, b, left_x, b - bracket_len)
        painter.drawLine(right_x, b, right_x - bracket_len, b)
        painter.drawLine(right_x, b, right_x, b - bracket_len)

        # Center crosshair (subtle)
        cx = (left_x + right_x) // 2
        cy = rect.center().y()
        painter.setPen(QPen(QColor(guide_color.red(), guide_color.green(), guide_color.blue(), 130), 1))
        painter.drawLine(cx - 12, cy, cx + 12, cy)
        painter.drawLine(cx, cy - 12, cx, cy + 12)

        # Bottom label inside scan zone
        tag_w = min(200, right_x - left_x - 8)
        tag_rect = QRect(cx - tag_w // 2, rect.bottom() - 32, tag_w, 24)
        painter.fillRect(tag_rect, QColor(9, 14, 23, 185))
        painter.setPen(guide_color)
        painter.setFont(QFont("Noto Sans CJK SC", 11, QFont.Bold))
        painter.drawText(tag_rect, Qt.AlignCenter, "有效扫码对齐区 (28%–72%)")

    def _draw_status_badge(self, painter: QPainter, outer: QRect):
        if self._scanning:
            badge_bg = QColor(20, 83, 45, 220)
            badge_fg = QColor("#86efac")
            text = "● 扫描取流中"
        elif self._status_ok:
            badge_bg = QColor(15, 23, 42, 200)
            badge_fg = QColor("#38bdf8")
            text = f"● {self._status_text}"
        else:
            badge_bg = QColor(69, 26, 3, 220)
            badge_fg = QColor("#fbbf24")
            text = f"▲ {self._status_text}"

        font = QFont("Noto Sans CJK SC", 11, QFont.Bold)
        painter.setFont(font)
        fm = painter.fontMetrics()
        w = min(outer.width() - 24, fm.horizontalAdvance(text) + 22)
        badge_rect = QRect(outer.left() + 10, outer.top() + 10, w, 26)
        painter.setPen(Qt.NoPen)
        painter.setBrush(badge_bg)
        painter.drawRoundedRect(badge_rect, 13, 13)
        painter.setPen(badge_fg)
        painter.drawText(badge_rect, Qt.AlignCenter, text)
