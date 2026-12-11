"""Linux 原生 SocketCAN 通信，不依赖 python-can，也不修改系统网卡配置。"""
import socket
import struct
import threading
import time
from .protocol import node_id

# Linux struct can_frame：can_id(4)、len(1)、padding(3)、data(8)。
_FRAME = struct.Struct('=IB3x8s')
_FILTER = struct.Struct('=II')
_EFF = 0x80000000
_RTR = 0x40000000
_SFF_MASK = 0x7FF


class CanError(RuntimeError):
    """CAN 接口、收发或协议会话异常。"""


class CanTimeout(CanError):
    """等待驱动器回复超时，命令可能已经在驱动器执行。"""


class SocketCanTransport:
    """一条总线使用一个实例，两个轴共用同一个收发锁。

    JC 回复没有事务序号，尤其 0x2A 不携带原请求寄存器。
    因而禁止其他进程同时控制相同电机，也不自动重发运动命令。
    超时后封锁本实例，防止迟到回复被后续命令误认；需排障后重建连接。
    重建连接不等于撤销已经发送的命令。
    """

    def __init__(self, channel, node_ids, timeout=0.3):
        if not timeout > 0 or timeout == float('inf'):
            raise ValueError('timeout 必须是有限正数')
        self.node_ids = frozenset(node_id(n) for n in node_ids)
        if not self.node_ids:
            raise ValueError('至少配置一个电机 ID')
        if not hasattr(socket, 'AF_CAN'):
            raise CanError('此通信层需要支持 SocketCAN 的 Linux 系统')
        self.timeout = timeout
        self._lock = threading.RLock()
        self._closed = False
        self._failed = False
        self._socket = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            # 匹配标准数据帧。CAN_ERR_FLAG 会把过滤器注册到错误帧列表。
            filters = b''.join(_FILTER.pack(0x580 + n, _SFF_MASK | _EFF | _RTR)
                               for n in sorted(self.node_ids))
            self._socket.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
            self._socket.bind((channel,))
            self._socket.settimeout(timeout)
        except OSError as exc:
            self._socket.close()
            raise CanError(f'无法打开 {channel}: {exc}') from exc

    def transact(self, motor_id, payload, matches):
        """发送一次并等待匹配的回复。matches 接收 8 字节数据区。"""
        node_id(motor_id)
        if motor_id not in self.node_ids or len(payload) != 8:
            raise ValueError('未配置该电机，或命令不是 8 字节')
        with self._lock:
            if self._closed or self._failed:
                raise CanError('CAN 会话已关闭或失步，请排查连接后重新创建实例')
            try:
                # 清除请求前已经到达的旧反馈，限制清理数量避免总线繁忙时死循环。
                self._socket.setblocking(False)
                for _ in range(256):
                    try:
                        self._socket.recv(_FRAME.size)
                    except BlockingIOError:
                        break
                else:
                    raise CanError('接收队列持续繁忙，请检查是否有其他控制程序')
                self._socket.settimeout(self.timeout)
                count = self._socket.send(_FRAME.pack(0x600 + motor_id, 8, payload))
                if count != _FRAME.size:
                    raise CanError('CAN 帧未完整发送')
                deadline = time.monotonic() + self.timeout
                while True:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise CanTimeout(f'电机 {motor_id} 回复超时；命令可能已执行')
                    self._socket.settimeout(remaining)
                    packet = self._socket.recv(_FRAME.size)
                    if len(packet) != _FRAME.size:
                        continue
                    can_id, length, data = _FRAME.unpack(packet)
                    if can_id == 0x580 + motor_id and length == 8 and matches(data):
                        return data
            except (socket.timeout, TimeoutError) as exc:
                self._failed = True
                raise CanTimeout(f'电机 {motor_id} 回复超时；命令可能已执行') from exc
            except (OSError, CanError) as exc:
                self._failed = True
                if isinstance(exc, CanError):
                    raise
                raise CanError(f'CAN 收发失败: {exc}') from exc
            finally:
                if not self._closed:
                    self._socket.settimeout(self.timeout)

    def close(self):
        """仅关闭通信；不会向电机发送停机/释放命令。"""
        with self._lock:
            if not self._closed:
                self._socket.close()
                self._closed = True

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()
