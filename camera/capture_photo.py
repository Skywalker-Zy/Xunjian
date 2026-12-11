#!/usr/bin/env python3
"""Capture 4K still images from the robot camera in an SSH terminal."""

from datetime import datetime
import os
from pathlib import Path
import sys
import tempfile
import termios
import time
import tty

import gi

gi.require_version("Gst", "1.0")
from gi.repository import Gst


DEVICE = "/dev/video0"
WARMUP_SECONDS = 1.5
PHOTO_DIR = Path(__file__).resolve().parent / "photos"


def pull_sample(pipeline, sink):
    sample = sink.emit("try-pull-sample", 5 * Gst.SECOND)
    if sample is not None:
        return sample

    message = pipeline.get_bus().pop_filtered(Gst.MessageType.ERROR)
    if message is not None:
        error, _ = message.parse_error()
        raise RuntimeError(error.message)
    if sink.get_property("eos"):
        raise RuntimeError("Camera stream ended")
    raise RuntimeError("No 4K frame received within five seconds")


def save_photo(jpeg):
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    path = PHOTO_DIR / f"photo_{timestamp}.jpg"
    with tempfile.NamedTemporaryFile(dir=PHOTO_DIR, suffix=".tmp", delete=False) as photo:
        temporary_path = Path(photo.name)
        try:
            photo.write(jpeg)
            photo.close()
            temporary_path.replace(path)
        finally:
            temporary_path.unlink(missing_ok=True)
    return path


def main():
    if not sys.stdin.isatty():
        print("An interactive terminal is required. Use ssh -t.", file=sys.stderr)
        return 1

    Gst.init(None)
    PHOTO_DIR.mkdir(exist_ok=True)
    terminal = sys.stdin.fileno()
    original_settings = termios.tcgetattr(terminal)
    pipeline = Gst.parse_launch(
        f"v4l2src device={DEVICE} ! "
        "image/jpeg,width=3840,height=2160 ! "
        "appsink name=photo sync=false max-buffers=1 drop=true"
    )
    sink = pipeline.get_by_name("photo")
    try:
        tty.setcbreak(terminal, termios.TCSANOW)
        print("Starting camera and waiting for it to settle...", flush=True)
        pipeline.set_state(Gst.State.PLAYING)
        pull_sample(pipeline, sink)
        time.sleep(WARMUP_SECONDS)
        sink.emit("try-pull-sample", 0)
        pull_sample(pipeline, sink)
        termios.tcflush(terminal, termios.TCIFLUSH)

        print("Space: take a 3840x2160 photo | q or Ctrl+C: quit", flush=True)
        print(f"Saving to {PHOTO_DIR}", flush=True)
        while True:
            key = os.read(terminal, 1)
            if key in (b"", b"q"):
                break
            if key == b" ":
                try:
                    # Skip any frame queued before this keypress.
                    sink.emit("try-pull-sample", 0)
                    frame = pull_sample(pipeline, sink).get_buffer()
                    path = save_photo(frame.extract_dup(0, frame.get_size()))
                    print(f"Saved {path}", flush=True)
                except (RuntimeError, OSError) as error:
                    print(f"Capture failed: {error}", file=sys.stderr, flush=True)
    except KeyboardInterrupt:
        print()
    except (RuntimeError, OSError) as error:
        print(f"Camera failed: {error}", file=sys.stderr, flush=True)
        return 1
    finally:
        try:
            pipeline.set_state(Gst.State.NULL)
        finally:
            termios.tcsetattr(terminal, termios.TCSADRAIN, original_settings)

    return 0


if __name__ == "__main__":
    sys.exit(main())
