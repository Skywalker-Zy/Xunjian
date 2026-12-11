"""JC V2.4 协议编解码。所有数值使用大端；此模块不访问硬件。"""
from dataclasses import dataclass
import math
import struct


class ProtocolError(ValueError):
    """报文长度、命令字、字段或取值不符合协议。"""


def node_id(value):
    if type(value) is not int or not 1 <= value <= 127:
        raise ProtocolError('电机 ID 必须是 1..127 的整数')
    return value


def scaled_position(degrees):
    """角度转 0.01° 整数。范围取自手册，而非整个 int32 范围。"""
    if not math.isfinite(degrees) or not -11796120 <= degrees <= 11796480:
        raise ProtocolError('位置非有限数或超出 JC 协议范围')
    return round(degrees * 100)


def read_register(address, width=4):
    if width not in (2, 4):
        raise ProtocolError('仅支持读取 2 或 4 字节')
    return struct.pack('>BHB4s', 0x4B if width == 2 else 0x43, address, 0, bytes(4))


def write_register(address, value, width=2, signed=False):
    if width not in (2, 4):
        raise ProtocolError('仅支持写入 2 或 4 字节')
    data = value.to_bytes(width, 'big', signed=signed)
    return struct.pack('>BHB', 0x2B if width == 2 else 0x23, address, 0) + data.ljust(4, b'\0')


def parse_register(data, address, width=4, signed=False):
    if len(data) != 8 or data[:4] != read_register(address, width)[:4]:
        raise ProtocolError('寄存器回复长度或头部不匹配')
    return int.from_bytes(data[4:4 + width], 'big', signed=signed)


def position_velocity(degrees, rpm):
    """PV：位置 int32×100，速度 uint16 整数 rpm；末字节保留为 0。"""
    if type(rpm) is not int or not 1 <= rpm <= 10000:
        raise ProtocolError('PV 速度必须是 1..10000 的整数 rpm')
    return struct.pack('>BiHB', 0x24, scaled_position(degrees), rpm, 0)


@dataclass(frozen=True)
class Feedback:
    """写回复瞬时状态；收到此回复不代表运动已经完成。"""
    position_deg: float
    velocity_rpm: float
    current_a: float


def parse_feedback(data):
    if len(data) != 8 or data[0] != 0x2A:
        raise ProtocolError('无效的写入反馈帧')
    # 位置只有 24 位，必须进行符号扩展，不能直接当作 uint32。
    return Feedback(int.from_bytes(data[1:4], 'big', signed=True) / 100,
                    int.from_bytes(data[4:6], 'big', signed=True),
                    int.from_bytes(data[6:8], 'big', signed=True) / 100)
