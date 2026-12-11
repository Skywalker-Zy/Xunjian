#!/usr/bin/env python3
"""Read Kitty keyboard events from a VS Code Remote-SSH terminal."""

import argparse
import os
from pathlib import Path
import re
import select
import signal
import subprocess
import sys
import termios
import time
import tty

KEYS = {ord(key): 1 << slot for slot, key in enumerate("wsadqert ")}
DIRECTIONS = 63
ENABLED = 512
FLAGS = 11  # Disambiguate, report event types, and encode printable keys.
QUERY = "\033[?u"
FRAME_PERIOD = 0.05
ACTIVE_POLL = 0.12
IDLE_POLL = 0.24
ACTIVE_TIMEOUT = 0.40
IDLE_TIMEOUT = 0.90
CSI = re.compile(rb"\x1b\[([0-?]*)([ -/]*)([@-~])")
KEY_EVENT = re.compile(rb"(\d+)(?:[:\d]*)(?:;(\d+)(?::([123]))?)?(?:;[:\d]*)?")


class Keyboard:
    def __init__(self, posture_only, probe):
        self.keys = 0
        self.focused = True
        self.last_activity = None
        self.online = False
        self.loss_reason = ""
        self.pending = b""
        self.posture_only = posture_only
        self.probe = probe

    def read(self, data):
        self.pending += data
        while True:
            start = self.pending.find(b"\x1b[")
            if start == -1:
                self.pending = b"\x1b" if self.pending.endswith(b"\x1b") else b""
                return
            self.pending = self.pending[start:]
            match = CSI.match(self.pending)
            if not match:
                if len(self.pending) > 128:
                    self.pending = b""
                return
            params, intermediate, final = match.groups()
            self.pending = self.pending[match.end():]
            if not intermediate:
                yield self.event(params, final)

    def event(self, params, final):
        if final == b"O" and not params:
            self.keys = 0
            self.focused = False
        elif final == b"I" and not params:
            self.keys = 0
            self.focused = True
        elif final == b"u" and params.startswith(b"?"):
            if params[1:].isdigit() and int(params[1:]) & FLAGS == FLAGS:
                self.last_activity = time.monotonic()
                self.online = True
            else:
                self.disconnect("Kitty key-reporting flags changed")
        elif final == b"u" and self.focused and self.connected():
            key = KEY_EVENT.fullmatch(params)
            if key:
                code = int(key[1])
                modifiers = int(key[2] or b"1") - 1
                event_type = int(key[3] or b"1")
                if event_type == 1 and (
                    code == 27 or (code in (67, 99) and modifiers & 4)
                ):
                    return False
                if 65 <= code <= 90:
                    code += 32
                bit = KEYS.get(code, 0)
                if self.probe and bit:
                    label = "Space" if code == 32 else chr(code).upper()
                    print(f"{label} {('press', 'repeat', 'release')[event_type - 1]}", flush=True)
                if self.posture_only and bit & DIRECTIONS:
                    return True
                if bit and event_type == 3:
                    self.keys &= ~bit
                    self.last_activity = time.monotonic()
                elif bit and event_type == 1 and not modifiers & (2 | 4 | 8 | 16 | 32):
                    self.keys |= bit
                    self.last_activity = time.monotonic()
                elif event_type == 2 and self.keys & bit & DIRECTIONS:
                    # A repeat for an already-held direction proves the input path is alive.
                    self.last_activity = time.monotonic()
        return True

    def disconnect(self, reason):
        self.keys = 0
        self.online = False
        self.loss_reason = reason

    def connected(self):
        if not self.online:
            return False
        moving = bool(self.keys & DIRECTIONS)
        limit = ACTIVE_TIMEOUT if moving else IDLE_TIMEOUT
        gap = time.monotonic() - self.last_activity
        if gap >= limit:
            mode = "direction held" if moving else "idle"
            self.disconnect(f"no terminal response or control key for {gap:.2f}s, {mode}")
        return self.online

    def mask(self):
        return ENABLED | self.keys if self.connected() and self.focused else 0


def terminal_write(message):
    sys.stdout.write(message)
    sys.stdout.flush()


def signal_exit(_signum, _frame):
    raise KeyboardInterrupt


def run(args):
    fd = sys.stdin.fileno()
    if not os.isatty(fd) or not sys.stdout.isatty():
        raise RuntimeError("Run this in the VS Code Remote-SSH integrated terminal.")

    settings = termios.tcgetattr(fd)
    keyboard = Keyboard(args.posture_only, args.probe)
    process = None
    last_mask = 0
    next_frame = 0.0
    last_query = float("-inf")
    deadline = time.monotonic() + 2.0
    announced = False
    lost = False

    def send(mask):
        if process is not None:
            timestamp = time.monotonic_ns() // 1_000_000
            process.stdin.write(f"{timestamp} {mask}\n")
            process.stdin.flush()

    tty.setraw(fd)
    try:
        raw_settings = termios.tcgetattr(fd)
        raw_settings[1] = settings[1]  # Keep normal output line endings.
        termios.tcsetattr(fd, termios.TCSANOW, raw_settings)
        terminal_write(f"\033[>{FLAGS}u\033[?1004h")
        while True:
            now = time.monotonic()
            poll_interval = ACTIVE_POLL if keyboard.keys & DIRECTIONS else IDLE_POLL
            if now - last_query >= poll_interval:
                terminal_write(QUERY)
                last_query = now

            if select.select([fd], [], [], 0.02)[0]:
                data = os.read(fd, 1024)
                if not data or b"\x03" in data:
                    break
                for keep_running in keyboard.read(data):
                    if not keep_running:
                        return
                    mask = keyboard.mask()
                    if mask != last_mask:
                        send(mask)
                        last_mask = mask

            connected = keyboard.connected()
            if not announced and connected:
                announced = True
                if not args.probe:
                    binary = Path(__file__).resolve().parents[2] / "build" / "a2_keyboard"
                    command = [binary, "--dry-run"] if args.dry_run else [binary]
                    process = subprocess.Popen(command, stdin=subprocess.PIPE, text=True)
                mode = ("key probe" if args.probe else "dry run" if args.dry_run
                        else "posture only" if args.posture_only else "live")
                print(f"Keyboard ready ({mode}). W/S travel, A/D yaw, Q/E strafe, "
                      "R stand, T down, Space stop, Esc exit.", flush=True)

            if not announced and time.monotonic() >= deadline:
                raise RuntimeError("Kitty key reporting unavailable. Enable "
                                   "terminal.integrated.enableKittyKeyboardProtocol and use "
                                   "the VS Code Remote-SSH terminal without a multiplexer.")

            if process is not None and process.poll() is not None:
                raise RuntimeError(f"A2 controller exited with code {process.returncode}.")

            heartbeat_lost = not connected
            if announced and heartbeat_lost != lost:
                lost = heartbeat_lost
                if lost:
                    print(f"Terminal heartbeat lost ({keyboard.loss_reason}); "
                          "input disabled.", flush=True)
                else:
                    print("Terminal reconnected; press R to re-arm.", flush=True)

            mask = keyboard.mask()
            now = time.monotonic()
            if mask != last_mask or (announced and now >= next_frame):
                send(mask)
                last_mask = mask
                next_frame = now + FRAME_PERIOD
    finally:
        try:
            if process is not None:
                try:
                    send(0)
                except (BrokenPipeError, OSError):
                    pass
                finally:
                    try:
                        process.stdin.close()
                    except OSError:
                        pass
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.terminate()
                    process.wait()
        finally:
            try:
                terminal_write("\033[?1004l\033[<u")
            finally:
                termios.tcsetattr(fd, termios.TCSADRAIN, settings)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_mutually_exclusive_group()
    modes.add_argument("--probe", action="store_true", help="print keys without opening the SDK")
    modes.add_argument("--dry-run", action="store_true", help="simulate commands without DDS")
    parser.add_argument("--posture-only", action="store_true", help="disable all direction keys")
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, signal_exit)
    signal.signal(signal.SIGHUP, signal_exit)
    try:
        run(args)
    except KeyboardInterrupt:
        return 0
    except (RuntimeError, OSError) as error:
        print(error, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
