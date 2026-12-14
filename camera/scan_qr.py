#!/usr/bin/env python3
"""Scan QR codes from the robot camera without a display."""

import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
from itertools import chain
import json
import os
from pathlib import Path
import re
import sys
import tempfile
import threading
import time

import cv2
import gi
import numpy as np
import zxingcpp

gi.require_version("Gst", "1.0")
from gi.repository import Gst

from capture_photo import DEVICE, pull_sample


# Fraction of the image width excluded on each side (0.28 keeps 28%-72%).
HORIZONTAL_EDGE_MARGIN = 0.28

OUTPUT = Path(__file__).resolve().with_name("qr_codes.json")
REAPPEAR_SECONDS = 1.0
SCAN_WORKERS = 6
MAX_PENDING_FRAMES = 10
MAX_CONSECUTIVE_BAD_FRAMES = 10
MAX_RETRY_REGIONS = 4
PREVIEW_INTERVAL_SECONDS = 0.15
QR_VALUE_PATTERN = re.compile(r"[0-9]+:[0-9]{8}")


def barcode_bounds(result):
    position = result.position
    corners = (
        position.top_left, position.top_right,
        position.bottom_left, position.bottom_right,
    )
    xs = [point.x for point in corners]
    ys = [point.y for point in corners]
    return min(xs), min(ys), max(xs) + 1, max(ys) + 1


def decode_qr(gray, *, return_errors=False):
    return zxingcpp.read_barcodes(
        np.ascontiguousarray(gray),
        formats=zxingcpp.BarcodeFormat.QRCode,
        try_downscale=False,
        text_mode=zxingcpp.TextMode.Plain,
        return_errors=return_errors,
    )


def decode_in_band(gray, band, *, return_errors=False):
    detections = []
    for result in decode_qr(gray, return_errors=return_errors):
        box = barcode_bounds(result)
        center_x = (box[0] + box[2] - 1) / 2
        if band[0] <= center_x < band[1]:
            detections.append((result, box))
    return detections


class QrScanner:
    def __init__(self):
        self.contrast = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(4, 4))

    def retry(self, gray, box, band):
        left, top, right, bottom = box
        padding = max(12, max(right - left, bottom - top) // 4)
        height, width = gray.shape
        region_left = max(0, left - padding)
        region = gray[
            max(0, top - padding):min(height, bottom + padding),
            region_left:min(width, right + padding),
        ]
        if not region.size:
            return ()

        original_width = region.shape[1]

        def read_codes(image):
            scale_x = image.shape[1] / original_width
            local_band = ((band[0] - region_left) * scale_x, (band[1] - region_left) * scale_x)
            return [result.text for result, _ in decode_in_band(image, local_band) if result.valid]

        scale = min(1.0, 640 / max(region.shape))
        if scale < 1.0:
            region = cv2.resize(region, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        codes = read_codes(region)
        if codes:
            return codes

        if max(region.shape) <= 240:
            region = cv2.resize(region, None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
        return read_codes(self.contrast.apply(region))

    def scan(self, gray):
        width = gray.shape[1]
        margin = width * HORIZONTAL_EDGE_MARGIN
        band = (margin, width - margin)
        results = decode_in_band(gray, band, return_errors=True)
        values = dict.fromkeys(result.text for result, _ in results if result.valid)
        covered = [box for result, box in results if result.valid]
        candidates = [box for result, box in results if not result.valid]
        # Try the full symbol before smaller, overlapping candidates.
        candidates.sort(key=lambda box: (box[2] - box[0]) * (box[3] - box[1]), reverse=True)
        attempts = 0
        for box in candidates:
            center_x = (box[0] + box[2]) // 2
            center_y = (box[1] + box[3]) // 2
            if any(x0 <= center_x < x1 and y0 <= center_y < y1 for x0, y0, x1, y1 in covered):
                continue
            recovered = self.retry(gray, box, band)
            if recovered:
                covered.append(box)
                values.update(dict.fromkeys(code for code in recovered if code))
            attempts += 1
            if attempts == MAX_RETRY_REGIONS:
                break
        return values


def load_columns(path):
    try:
        content = path.read_text(encoding="utf-8")
    except FileNotFoundError:
        return {}
    if not content.strip():
        return {}

    results = json.loads(content)
    if isinstance(results, list):
        columns = {"1": results}
    else:
        columns = results.get("columns") if isinstance(results, dict) else None
    if not isinstance(columns, dict) or any(
        not key.isascii() or not key.isdecimal() or key.startswith("0")
        or not isinstance(values, list) or any(not isinstance(value, str) for value in values)
        for key, values in columns.items()
    ):
        raise ValueError(f"{path} must contain a QR result object keyed by positive column numbers")
    return columns


def save_columns(path, columns):
    with tempfile.NamedTemporaryFile(
        mode="w", encoding="utf-8", dir=path.parent, delete=False
    ) as temporary:
        temporary_path = Path(temporary.name)
        try:
            ordered = {key: columns[key] for key in sorted(columns, key=int)}
            json.dump({"columns": ordered}, temporary, ensure_ascii=False, indent=2)
            temporary.write("\n")
            temporary.close()
            temporary_path.replace(path)
        finally:
            temporary_path.unlink(missing_ok=True)


def write_preview_frame(preview_path, jpeg):
    tmp_path = preview_path.with_name(f".{preview_path.name}.{os.getpid()}.tmp")
    try:
        tmp_path.write_bytes(jpeg)
        tmp_path.replace(preview_path)
    except OSError:
        try:
            tmp_path.unlink(missing_ok=True)
        except OSError:
            pass


def decode_frames(pipeline, sink):
    worker = threading.local()
    preview_env = os.environ.get("QR_PREVIEW_PATH", "").strip()
    preview_path = Path(preview_env) if preview_env else None
    last_preview_at = 0.0

    def initialize():
        worker.scanner = QrScanner()

    def decode(jpeg):
        if not jpeg:
            return None
        try:
            gray = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
        except cv2.error:
            return None
        if gray is None or not gray.size:
            return None
        return worker.scanner.scan(gray)

    try:
        with ThreadPoolExecutor(max_workers=SCAN_WORKERS, initializer=initialize) as executor:
            pending = deque()
            bad_frames = 0
            while True:
                while pending and (len(pending) >= MAX_PENDING_FRAMES or pending[0].done()):
                    codes = pending.popleft().result()
                    if codes is None:
                        bad_frames += 1
                        if bad_frames >= MAX_CONSECUTIVE_BAD_FRAMES:
                            raise RuntimeError(f"相机连续 {bad_frames} 帧 JPEG 无法解码")
                    else:
                        bad_frames = 0
                        yield codes
                sample = pull_sample(pipeline, sink)
                buffer = sample.get_buffer()
                jpeg = buffer.extract_dup(0, buffer.get_size())
                if preview_path is not None:
                    now = time.monotonic()
                    if now - last_preview_at >= PREVIEW_INTERVAL_SECONDS:
                        last_preview_at = now
                        write_preview_frame(preview_path, jpeg)
                pending.append(executor.submit(decode, jpeg))
    finally:
        if preview_path is not None:
            try:
                preview_path.unlink(missing_ok=True)
            except OSError:
                pass


def qr_index_key(value):
    prefix, separator, _ = value.partition(":")
    if separator:
        try:
            return (0, int(prefix))
        except ValueError:
            pass
    return (1, 0)


def scan_frames(frames, output, column):
    # Wait for a working camera before clearing the selected column.
    first_codes = next(frames)
    columns = load_columns(output)
    column_key = str(column)
    saved = {}
    last_seen = {}
    try:
        columns[column_key] = []
        save_columns(output, columns)
        print("QR reader ready", flush=True)
        for codes in chain((first_codes,), frames):
            now = time.monotonic()
            last_seen = {
                value: seen for value, seen in last_seen.items()
                if now - seen < REAPPEAR_SECONDS
            }
            changed = False
            for value in codes:
                if not QR_VALUE_PATTERN.fullmatch(value):
                    continue
                if value not in last_seen:
                    print(f"QR: {json.dumps(value, ensure_ascii=False)}", flush=True)
                last_seen[value] = now
                if value not in saved:
                    saved[value] = None
                    changed = True
            if changed:
                columns[column_key] = list(saved)
                save_columns(output, columns)
    except KeyboardInterrupt:
        columns[column_key] = sorted(saved, key=qr_index_key)
        save_columns(output, columns)
        raise


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("column", nargs="?", type=int, default=1, help="column number (default: 1)")
    options = parser.parse_args(argv)
    if options.column < 1:
        parser.error("column must be a positive integer")

    cv2.setNumThreads(1)
    Gst.init(None)
    pipeline = Gst.parse_launch(
        f"v4l2src device={DEVICE} ! "
        "image/jpeg,width=3840,height=2160,framerate=30/1 ! "
        "appsink name=frames sync=false max-buffers=1 drop=true"
    )
    try:
        pipeline.set_state(Gst.State.PLAYING)
        print(f"Scanning {DEVICE} at 3840x2160 @ 30 fps | Ctrl+C: quit", flush=True)
        print(f"Column {options.column} QR codes: {OUTPUT}", flush=True)
        with closing(decode_frames(pipeline, pipeline.get_by_name("frames"))) as frames:
            scan_frames(frames, OUTPUT, options.column)
    except KeyboardInterrupt:
        print()
    except (OSError, RuntimeError, ValueError) as error:
        print(f"QR scanner failed: {error}", file=sys.stderr)
        return 1
    finally:
        pipeline.set_state(Gst.State.NULL)
    return 0


if __name__ == "__main__":
    sys.exit(main())
