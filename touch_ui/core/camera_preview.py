"""Dual-mode live camera preview worker: direct GStreamer when idle, /dev/shm during scan."""

from pathlib import Path
import threading
import time

from PyQt5.QtCore import Qt, QThread, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen

try:
    import gi

    gi.require_version("Gst", "1.0")
    from gi.repository import Gst

    GST_AVAILABLE = True
except Exception:
    Gst = None
    GST_AVAILABLE = False


CAMERA_DEVICE = "/dev/video0"
PREVIEW_SHM_PATH = Path("/dev/shm/touch_ui_preview.jpg")
PREVIEW_MAX_WIDTH = 720
PREVIEW_FPS_INTERVAL = 1.0 / 15.0

MODE_DIRECT = "direct"
MODE_SHARED = "shared"
MODE_PAUSED = "paused"


def _decode_jpeg_to_qimage(jpeg_bytes: bytes) -> QImage:
    image = QImage.fromData(jpeg_bytes, "JPG")
    if image.isNull():
        return image
    if image.width() > PREVIEW_MAX_WIDTH:
        image = image.scaledToWidth(PREVIEW_MAX_WIDTH, Qt.FastTransformation)
    return image


class CameraPreviewWorker(QThread):
    """Streams live camera frames without colliding with camera/scan_qr.py."""

    frame_ready = pyqtSignal(QImage)
    status_changed = pyqtSignal(str, bool)

    def __init__(self, dry_run: bool = False, device: str = CAMERA_DEVICE, parent=None):
        super().__init__(parent)
        self.dry_run = dry_run
        self.device = device
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._direct_released = threading.Event()
        self._direct_released.set()
        self._target_mode = MODE_DIRECT
        self._last_shm_mtime = 0
        self._dry_tick = 0

    def enter_scan_mode(self, wait_timeout_s: float = 4.0) -> bool:
        """Switch to shared-memory preview and wait until /dev/video0 is fully closed."""
        with self._lock:
            self._target_mode = MODE_SHARED
            self._last_shm_mtime = 0
        if self.dry_run:
            return True
        return self._direct_released.wait(timeout=wait_timeout_s)

    def enter_direct_mode(self):
        """Return to direct GStreamer camera preview."""
        with self._lock:
            self._target_mode = MODE_DIRECT

    def pause_preview(self):
        """Pause camera streaming (e.g., while screensaver is active)."""
        with self._lock:
            self._target_mode = MODE_PAUSED

    def stop(self):
        self._stop_event.set()
        self.wait(3000)

    def _get_target_mode(self) -> str:
        with self._lock:
            return self._target_mode

    def _open_pipeline(self):
        if not GST_AVAILABLE:
            return None, None, "缺少 GStreamer (gi)"
        if not Path(self.device).exists():
            return None, None, f"未检测到相机 {self.device}"

        candidates = [
            f"v4l2src device={self.device} ! "
            "image/jpeg,width=1280,height=720,framerate=30/1 ! "
            "appsink name=preview sync=false max-buffers=1 drop=true",
            f"v4l2src device={self.device} ! "
            "image/jpeg,width=3840,height=2160,framerate=30/1 ! "
            "appsink name=preview sync=false max-buffers=1 drop=true",
            f"v4l2src device={self.device} ! "
            "image/jpeg ! "
            "appsink name=preview sync=false max-buffers=1 drop=true",
        ]
        last_error = "无法打开相机流"
        for desc in candidates:
            pipeline = None
            try:
                pipeline = Gst.parse_launch(desc)
                sink = pipeline.get_by_name("preview")
                pipeline.set_state(Gst.State.PLAYING)
                sample = sink.emit("try-pull-sample", 2 * Gst.SECOND)
                if sample is not None:
                    return pipeline, sink, ""
                msg = pipeline.get_bus().pop_filtered(Gst.MessageType.ERROR)
                if msg is not None:
                    err, _ = msg.parse_error()
                    last_error = err.message
                pipeline.set_state(Gst.State.NULL)
            except Exception as exc:
                last_error = str(exc)
                if pipeline is not None:
                    try:
                        pipeline.set_state(Gst.State.NULL)
                    except Exception:
                        pass
        return None, None, last_error

    @staticmethod
    def _close_pipeline(pipeline):
        if pipeline is None:
            return
        try:
            pipeline.set_state(Gst.State.NULL)
            pipeline.get_state(Gst.SECOND)
        except Exception:
            pass

    def _make_dry_frame(self, scanning: bool) -> QImage:
        self._dry_tick += 1
        img = QImage(640, 360, QImage.Format_RGB32)
        img.fill(QColor("#111927"))
        painter = QPainter(img)
        painter.setRenderHint(QPainter.Antialiasing)
        pen = QPen(QColor("#1e2d42"), 1)
        painter.setPen(pen)
        for x in range(0, 640, 40):
            painter.drawLine(x, 0, x, 360)
        for y in range(0, 360, 40):
            painter.drawLine(0, y, 640, y)
        painter.setPen(QColor("#38bdf8" if not scanning else "#22c55e"))
        painter.setFont(QFont("Noto Sans CJK SC", 16, QFont.Bold))
        label = "模拟扫描取流中..." if scanning else "模拟相机预览 (--dry-run)"
        painter.drawText(img.rect(), Qt.AlignCenter, f"{label}\n帧 #{self._dry_tick}")
        painter.end()
        return img

    def run(self):
        if self.dry_run:
            self.status_changed.emit("模拟相机就绪", True)
            while not self._stop_event.is_set():
                mode = self._get_target_mode()
                self.frame_ready.emit(self._make_dry_frame(mode == MODE_SHARED))
                self._stop_event.wait(0.2)
            return

        if GST_AVAILABLE:
            Gst.init(None)

        pipeline = None
        sink = None
        last_status = None
        last_emit = 0.0

        def emit_status(text: str, ok: bool):
            nonlocal last_status
            if last_status != (text, ok):
                last_status = (text, ok)
                self.status_changed.emit(text, ok)

        try:
            while not self._stop_event.is_set():
                mode = self._get_target_mode()

                if mode == MODE_DIRECT:
                    if pipeline is None:
                        self._direct_released.clear()
                        emit_status("正在连接相机...", False)
                        pipeline, sink, err = self._open_pipeline()
                        if pipeline is None:
                            self._direct_released.set()
                            emit_status(f"相机未就绪: {err}", False)
                            self._stop_event.wait(1.5)
                            continue
                        emit_status("实时预览", True)

                    sample = sink.emit("try-pull-sample", int(0.3 * Gst.SECOND))
                    if sample is None:
                        msg = pipeline.get_bus().pop_filtered(Gst.MessageType.ERROR)
                        if msg is not None or sink.get_property("eos"):
                            self._close_pipeline(pipeline)
                            pipeline = None
                            sink = None
                            self._direct_released.set()
                            emit_status("相机断流，重试中...", False)
                            self._stop_event.wait(1.0)
                        continue

                    now = time.monotonic()
                    if now - last_emit < PREVIEW_FPS_INTERVAL:
                        continue
                    last_emit = now
                    buf = sample.get_buffer()
                    jpeg = buf.extract_dup(0, buf.get_size())
                    image = _decode_jpeg_to_qimage(jpeg)
                    if not image.isNull():
                        self.frame_ready.emit(image)

                elif mode == MODE_SHARED:
                    if pipeline is not None:
                        self._close_pipeline(pipeline)
                        pipeline = None
                        sink = None
                    self._direct_released.set()
                    emit_status("扫描取流中", True)

                    try:
                        stat = PREVIEW_SHM_PATH.stat()
                        if stat.st_mtime_ns != self._last_shm_mtime and stat.st_size > 0:
                            data = PREVIEW_SHM_PATH.read_bytes()
                            image = _decode_jpeg_to_qimage(data)
                            if not image.isNull():
                                self._last_shm_mtime = stat.st_mtime_ns
                                self.frame_ready.emit(image)
                    except OSError:
                        pass
                    self._stop_event.wait(0.08)

                else:
                    if pipeline is not None:
                        self._close_pipeline(pipeline)
                        pipeline = None
                        sink = None
                    last_emit = 0.0
                    self._direct_released.set()
                    self._stop_event.wait(0.1)
        finally:
            self._close_pipeline(pipeline)
            self._direct_released.set()
