"""SocketCAN 层测试：Linux ABI、过滤器、旧帧排除、超时失步与关闭。"""
import socket
import struct
import unittest
from unittest.mock import patch
from gimbal_driver.transport import SocketCanTransport, CanTimeout, CanError


FRAME = struct.Struct('=IB3x8s')
REPLY = bytes.fromhex('43 00 08 00 00 00 8C A0')
REQUEST = bytes.fromhex('43 00 08 00 00 00 00 00')


class FakeSocket:
    def __init__(self):
        self.queue = [FRAME.pack(0x581, 8, REPLY)]  # 请求前的旧帧
        self.sent = []
        self.closed = False
        self.no_reply = False

    def setsockopt(self, level, option, value):
        self.filter = value

    def bind(self, address):
        self.address = address

    def settimeout(self, value):
        self.blocking = True

    def setblocking(self, value):
        self.blocking = value

    def send(self, data):
        self.sent.append(data)
        if not self.no_reply:
            self.queue.extend([
                FRAME.pack(0x582, 8, REPLY),  # 另一轴
                FRAME.pack(0x80000581, 8, REPLY),  # 扩展帧
                FRAME.pack(0x581, 7, REPLY),  # DLC 错误
                FRAME.pack(0x581, 8, bytes(8)),  # 命令不匹配
                FRAME.pack(0x581, 8, REPLY)])
        return len(data)

    def recv(self, size):
        if self.queue:
            return self.queue.pop(0)
        if not self.blocking:
            raise BlockingIOError()
        raise socket.timeout()

    def close(self):
        self.closed = True


@unittest.skipUnless(hasattr(socket, 'AF_CAN'), 'SocketCAN 层测试在 Linux 运行')
class TransportTests(unittest.TestCase):
    def setUp(self):
        self.fake = FakeSocket()
        self.patch = patch('gimbal_driver.transport.socket.socket', return_value=self.fake)
        self.patch.start()
        self.addCleanup(self.patch.stop)
        self.transport = SocketCanTransport('can0', [1, 2])
        self.addCleanup(self.transport.close)

    def test_abi_filter_and_matching(self):
        result = self.transport.transact(1, REQUEST, lambda d: d[:4] == REQUEST[:4])
        self.assertEqual(result, REPLY)
        self.assertEqual(len(self.fake.sent[0]), 16)
        self.assertEqual(FRAME.unpack(self.fake.sent[0]), (0x601, 8, REQUEST))
        self.assertEqual(struct.unpack('=IIII', self.fake.filter), (0x581, 0xC00007FF, 0x582, 0xC00007FF))

    def test_timeout_no_retry_and_poisoned_session(self):
        self.fake.no_reply = True
        with self.assertRaises(CanTimeout):
            self.transport.transact(1, REQUEST, lambda d: True)
        self.assertEqual(len(self.fake.sent), 1)
        with self.assertRaises(CanError):
            self.transport.transact(1, REQUEST, lambda d: True)
        self.assertEqual(len(self.fake.sent), 1)

    def test_closed_session(self):
        self.transport.close()
        self.transport.close()
        with self.assertRaises(CanError):
            self.transport.transact(1, REQUEST, lambda d: True)

    def test_unconfigured_motor(self):
        with self.assertRaises(ValueError):
            self.transport.transact(3, REQUEST, lambda d: True)
        self.assertEqual(self.fake.sent, [])


if __name__ == '__main__':
    unittest.main()
