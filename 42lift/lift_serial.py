#!/usr/bin/env python3
"""Standalone ZDT X42S Emm serial driver for one 42lift actuator."""

import argparse
import math
import struct
import sys
import time
from contextlib import suppress
from dataclasses import dataclass
from enum import IntFlag

import serial


# The Orin NX udev rule binds this alias to the lift's physical USB socket.
SERIAL_PORT = "/dev/42lift"
BAUD_RATE = 115200
MOTOR_ADDRESS = 1
EMM_PULSES_PER_REV = 3200        # 1.8 degree motor at 16 microsteps
EMM_SPEED_SCALE = 1              # 10 when S_Vel_IS is enabled
EMM_ACCELERATION = 100           # Emm acceleration level
REPLY_TIMEOUT = 0.3              # Seconds

CHECKSUM = 0x6B                  # Drive Checksum setting: fixed 0x6B
POSITION = 0x36
MOTOR_STATUS = 0x3A
HOME_STATUS = 0x3B
HOME_CONFIG = 0x22
HOME = 0x9A
CANCEL_HOME = 0x9C
CLEAR_STALL = 0x0E
ENABLE = 0xF3
SPEED = 0xF6
MOVE = 0xFD
STOP = 0xFE
MAX_POSITION_PULSES = 0xFFFFFFFF
ENCODER_COUNTS_PER_REV = 65536
REPLY_LENGTHS = {
    POSITION: 8, MOTOR_STATUS: 4, HOME_STATUS: 4, HOME_CONFIG: 18,
    HOME: 4, CANCEL_HOME: 4, CLEAR_STALL: 4, ENABLE: 4,
    SPEED: 4, MOVE: 4, STOP: 4,
}


@dataclass(frozen=True)
class LiftConfig:
    """Serial and drive settings. Construct one from the caller's parameters."""

    port: str = SERIAL_PORT
    baud_rate: int = BAUD_RATE
    address: int = MOTOR_ADDRESS
    reply_timeout: float = REPLY_TIMEOUT
    emm_pulses_per_rev: int = EMM_PULSES_PER_REV
    emm_speed_scale: int = EMM_SPEED_SCALE
    emm_acceleration: int = EMM_ACCELERATION

    def __post_init__(self):
        if not 1 <= self.address <= 255:
            raise ValueError("motor address must be between 1 and 255")
        if not math.isfinite(self.reply_timeout) or self.reply_timeout <= 0:
            raise ValueError("reply timeout must be positive")
        if self.emm_pulses_per_rev <= 0:
            raise ValueError("Emm pulses per revolution must be positive")
        if self.emm_speed_scale not in (1, 10):
            raise ValueError("Emm speed scale must be 1 or 10")
        if not isinstance(self.emm_acceleration, int) or not 0 <= self.emm_acceleration <= 255:
            raise ValueError("Emm acceleration must be between 0 and 255")


class DriveError(RuntimeError):
    """The drive rejected a command or reported an invalid state."""


class MotorStatus(IntFlag):
    ENABLED = 0x01
    AT_TARGET = 0x02
    STALLED = 0x04
    STALL_PROTECTION = 0x08


@dataclass(frozen=True)
class HomeSettings:
    mode: int
    ccw: bool
    rpm: int
    timeout_ms: int


class LiftSerial:
    """Use one caller at a time, such as a mutually exclusive callback group.

    Position is motor shaft degrees, velocity is motor RPM, and positive is CW.
    Importing this module does not open a port. Construction opens the port.
    """

    def __init__(
        self, port: str = SERIAL_PORT, address: int = MOTOR_ADDRESS,
        *, config: LiftConfig | None = None,
    ):
        self.config = config if config is not None else LiftConfig(port=port, address=address)
        self.address = self.config.address
        self._buffer = bytearray()
        self._home_complete = False
        self._home_deadline = None
        self._seen_homing = False
        self._port = serial.Serial(
            port=self.config.port, baudrate=self.config.baud_rate, bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
            timeout=min(0.02, self.config.reply_timeout),
            write_timeout=self.config.reply_timeout, exclusive=True,
        )
        try:
            self._port.reset_input_buffer()
        except serial.SerialException:
            self._port.close()
            raise

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()

    def close(self) -> None:
        """Release the serial device. Call stop first if motion must stop."""
        self._port.close()

    def _read_frame(self, deadline):
        while time.monotonic() < deadline:
            while len(self._buffer) >= 2:
                length = REPLY_LENGTHS.get(self._buffer[1])
                if self._buffer[0] != self.address or length is None:
                    del self._buffer[0]
                    continue
                if len(self._buffer) < length:
                    break
                if self._buffer[length - 1] != CHECKSUM:
                    del self._buffer[0]
                    continue
                frame = bytes(self._buffer[:length])
                del self._buffer[:length]
                return frame
            self._buffer.extend(self._port.read(self._port.in_waiting or 1))
        return None

    def _exchange(self, function, payload=b""):
        frame = bytes((self.address, function)) + payload + bytes((CHECKSUM,))
        if self._port.write(frame) != len(frame):
            raise serial.SerialTimeoutException("incomplete serial write")
        deadline = time.monotonic() + self.config.reply_timeout
        while True:
            reply = self._read_frame(deadline)
            if reply is None:
                self._buffer.clear()
                raise TimeoutError(f"no valid reply for command 0x{function:02X}")
            if reply[1] in (HOME, MOVE) and reply[2] == 0x9F:
                if reply[1] == HOME:
                    self._home_complete = True
                continue
            if reply[1] == function:
                return reply[2:-1]

    def _command(self, function, payload, allowed=(0x02,)):
        status = self._exchange(function, payload)[0]
        if status not in allowed:
            raise DriveError(f"command 0x{function:02X} returned status 0x{status:02X}")
        return status

    def _speed_field(self, rpm):
        if not math.isfinite(rpm) or not 0 <= rpm <= 3000:
            raise ValueError("speed magnitude must be between 0 and 3000 RPM")
        raw = round(rpm * self.config.emm_speed_scale)
        if (rpm > 0 and raw == 0) or raw > 3000:
            raise ValueError("speed is outside the configured firmware resolution or range")
        return raw

    def _acceleration_field(self, acceleration: int | None) -> int:
        level = self.config.emm_acceleration if acceleration is None else acceleration
        if not isinstance(level, int) or not 0 <= level <= 255:
            raise ValueError("Emm acceleration must be an integer between 0 and 255")
        return level

    def set_speed(self, rpm: float, *, acceleration: int | None = None) -> None:
        """Send signed motor RPM. A nonzero command runs until changed or stopped."""
        level = self._acceleration_field(acceleration)
        if rpm == 0:
            self.stop()
            return
        if self._home_deadline is not None:
            raise DriveError("cancel or finish homing before setting speed")
        speed = self._speed_field(abs(rpm))
        direction = int(rpm < 0)
        payload = struct.pack(">BHBB", direction, speed, level, 0)
        self._command(SPEED, payload)

    def stop(self) -> None:
        """Cancel active homing or send the drive's immediate stop command."""
        if self._home_deadline is not None:
            self.cancel_home()
        else:
            self._command(STOP, b"\x98\x00")

    def move(
        self, degrees: float, rpm: float, *,
        absolute: bool = False, acceleration: int | None = None,
    ) -> None:
        """Send a position command and check acceptance. Units are motor shaft degrees."""
        if not math.isfinite(degrees):
            raise ValueError("position angle must be finite")
        pulses_per_degree = self.config.emm_pulses_per_rev / 360
        if abs(degrees) > MAX_POSITION_PULSES / pulses_per_degree:
            raise ValueError("position exceeds the protocol field")
        pulses = round(degrees * pulses_per_degree)
        if degrees != 0 and pulses == 0:
            raise ValueError("position is below the firmware resolution")
        self.move_pulses(pulses, rpm, absolute=absolute, acceleration=acceleration)

    def move_pulses(
        self, pulses: int, rpm: float, *,
        absolute: bool = False, acceleration: int | None = None,
    ) -> None:
        """Send signed Emm command pulses relative to the live position or drive zero."""
        if self._home_deadline is not None:
            raise DriveError("cancel or finish homing before commanding a position")
        if not isinstance(pulses, int) or abs(pulses) > MAX_POSITION_PULSES:
            raise ValueError("position pulses must be an integer with magnitude up to 4294967295")
        if rpm <= 0:
            raise ValueError("position speed must be positive")
        speed = self._speed_field(rpm)
        level = self._acceleration_field(acceleration)
        direction = int(pulses < 0)
        mode = 1 if absolute else 2
        payload = struct.pack(">BHBIBB", direction, speed, level, abs(pulses), mode, 0)
        self._command(MOVE, payload)

    def _read_position_counts(self) -> int:
        sign, magnitude = struct.unpack(">BI", self._exchange(POSITION))
        if sign not in (0, 1):
            raise DriveError(f"invalid position sign 0x{sign:02X}")
        return -magnitude if sign else magnitude

    def read_position(self) -> float:
        """Return the signed shaft angle in degrees relative to the drive's zero."""
        return self._read_position_counts() * 360 / ENCODER_COUNTS_PER_REV

    def read_position_pulses(self) -> int:
        """Return the measured position rounded to signed Emm command pulses."""
        counts = self._read_position_counts()
        return round(counts * self.config.emm_pulses_per_rev / ENCODER_COUNTS_PER_REV)

    def enable(self) -> None:
        """Enable the motor before motion."""
        self._command(ENABLE, b"\xab\x01\x00")

    def read_motor_status(self) -> MotorStatus:
        return MotorStatus(self._exchange(MOTOR_STATUS)[0])

    def is_stalled(self) -> bool:
        """Report live stall detection or latched stall protection."""
        return bool(self.read_motor_status() & (MotorStatus.STALLED | MotorStatus.STALL_PROTECTION))

    def clear_stall(self) -> None:
        """Acknowledge drive protection. The firmware shares this reset with overcurrent/heat."""
        self._command(CLEAR_STALL, b"\x52")

    def read_home_settings(self) -> HomeSettings:
        """Read the drive's configured homing mode, direction, RPM and timeout."""
        mode, direction, rpm, timeout_ms = struct.unpack_from(">BBHI", self._exchange(HOME_CONFIG))
        if mode > 5 or direction not in (0, 1):
            raise DriveError("invalid homing settings in drive reply")
        return HomeSettings(mode, bool(direction), rpm, timeout_ms)

    def _check_home_status(self):
        flags = self._exchange(HOME_STATUS)[0]
        if flags & 0x30:
            raise DriveError(f"drive protection active (home flags 0x{flags:02X})")
        return flags

    def start_home(self, timeout: float = 12.0, *, coordinate_zero: bool = False) -> None:
        """Start the configured home mode and return after acceptance. Call poll_home repeatedly."""
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("home timeout must be positive")
        if self._home_deadline is not None or self._check_home_status() & 0x04:
            raise DriveError("drive is already homing")
        mode = 0x04 if coordinate_zero else self.read_home_settings().mode
        self._home_complete = False
        self._seen_homing = False
        self._home_deadline = time.monotonic() + timeout
        try:
            status = self._command(HOME, bytes((mode, 0)), allowed=(0x02, 0x12, 0x22))
            if status == 0x12 and mode == 0x04 and abs(self.read_position()) <= 0.8:
                self._home_complete = True
            elif status != 0x02:
                raise DriveError(f"home returned 0x{status:02X}; verify the zero and limit switch")
        except (DriveError, TimeoutError, serial.SerialException, KeyboardInterrupt):
            with suppress(DriveError, TimeoutError, serial.SerialException):
                self.cancel_home()
            raise

    def poll_home(self) -> float | None:
        """Poll once. Return None while homing or the final angle in degrees."""
        if self._home_deadline is None:
            raise DriveError("there is no active homing operation")
        try:
            if time.monotonic() >= self._home_deadline:
                raise TimeoutError("home completion was not confirmed")
            flags = self._check_home_status()
            if flags & 0x08:
                raise DriveError("drive reported homing failure")
            if flags & 0x04:
                self._seen_homing = True
                return None
            if self._seen_homing or self._home_complete:
                self._home_deadline = None
                return self.read_position()
            return None
        except (DriveError, TimeoutError, serial.SerialException, KeyboardInterrupt):
            with suppress(DriveError, TimeoutError, serial.SerialException):
                if self._home_deadline is not None:
                    self.cancel_home()
            raise

    def cancel_home(self) -> None:
        """Send the drive's homing cancel command and check acceptance."""
        self._command(CANCEL_HOME, b"\x48")
        self._home_deadline = None

    def home(self, timeout: float = 12.0, *, coordinate_zero: bool = False) -> float:
        """Start homing and wait for the final angle. Use polling in callbacks."""
        self.start_home(timeout, coordinate_zero=coordinate_zero)
        try:
            while True:
                position = self.poll_home()
                if position is not None:
                    return position
                time.sleep(0.05)
        except KeyboardInterrupt:
            if self._home_deadline is not None:
                with suppress(DriveError, TimeoutError, serial.SerialException):
                    self.cancel_home()
            raise


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default=SERIAL_PORT, help=f"serial device (default {SERIAL_PORT})")
    commands = parser.add_subparsers(dest="command", required=True)
    read = commands.add_parser("read", help="read the position in signed command pulses")
    read.add_argument("--degrees", action="store_true", help="display the shaft angle in degrees")
    commands.add_parser("enable", help="enable the motor")
    commands.add_parser("status", help="read enable, at-target and stall flags")
    commands.add_parser("clear-stall", help="reset the drive's latched protection")
    commands.add_parser("home-settings", help="read the configured homing settings")
    home = commands.add_parser("home", help="run the configured homing mode and wait")
    home.add_argument("--timeout", type=float, default=12.0)
    home.add_argument("--coordinate-zero", action="store_true", help="return to an existing zero")
    speed = commands.add_parser("speed", help="run at signed RPM for a given time, then stop")
    speed.add_argument("rpm", type=float)
    speed.add_argument("--seconds", type=float, default=1.0)
    speed.add_argument("--accel", type=int, help="Emm acceleration level (0 to 255)")
    for name, unit, value_type in (("move", "degrees", float), ("move-pulses", "pulses", int)):
        move = commands.add_parser(name, help=f"send a position command in {unit}")
        move.add_argument("target", metavar=unit, type=value_type)
        move.add_argument("--rpm", type=float, default=10.0)
        move.add_argument("--accel", type=int, help="Emm acceleration level (0 to 255)")
        move.add_argument("--absolute", action="store_true", help="use the drive's coordinate zero")
    commands.add_parser("stop", help="stop the current motion")
    args = parser.parse_args()
    if args.command == "speed" and (not math.isfinite(args.seconds) or args.seconds <= 0):
        parser.error("--seconds must be positive")

    try:
        with LiftSerial(args.port) as drive:
            if args.command == "read":
                if args.degrees:
                    print(f"{drive.read_position():.3f} deg")
                else:
                    print(drive.read_position_pulses())
            elif args.command == "enable":
                drive.enable()
                print("Enable accepted.")
            elif args.command == "status":
                status = drive.read_motor_status()
                print(
                    f"0x{status:02X} enabled={bool(status & MotorStatus.ENABLED)} "
                    f"at_target={bool(status & MotorStatus.AT_TARGET)} "
                    f"stalled={bool(status & MotorStatus.STALLED)} "
                    f"stall_protection={bool(status & MotorStatus.STALL_PROTECTION)}"
                )
            elif args.command == "clear-stall":
                drive.clear_stall()
                print(f"Protection reset accepted. Stalled: {drive.is_stalled()}.")
            elif args.command == "home-settings":
                settings = drive.read_home_settings()
                direction = "CCW" if settings.ccw else "CW"
                print(
                    f"mode=0x{settings.mode:02X} direction={direction} "
                    f"speed={settings.rpm} RPM timeout={settings.timeout_ms} ms"
                )
            elif args.command == "home":
                angle = drive.home(args.timeout, coordinate_zero=args.coordinate_zero)
                print(f"Home completed. Position: {angle:.3f} deg")
            elif args.command == "speed":
                if args.rpm == 0:
                    drive.stop()
                else:
                    try:
                        drive.set_speed(args.rpm, acceleration=args.accel)
                        time.sleep(args.seconds)
                    except (TimeoutError, serial.SerialException, KeyboardInterrupt):
                        with suppress(DriveError, TimeoutError, serial.SerialException):
                            drive.stop()
                        raise
                    drive.stop()
                print("Stop accepted.")
            elif args.command in ("move", "move-pulses"):
                move = drive.move if args.command == "move" else drive.move_pulses
                move(
                    args.target, args.rpm, absolute=args.absolute, acceleration=args.accel,
                )
                print("Position command accepted. Use 'read' to verify travel.")
            elif args.command == "stop":
                drive.stop()
                print("Stop accepted.")
    except (DriveError, OSError, ValueError) as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    return 0


if __name__ == "__main__":
    sys.exit(main())
