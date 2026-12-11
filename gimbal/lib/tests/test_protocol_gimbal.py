"""离线测试：协议手册向量、符号、比例、限位与双轴调用；不需要 CAN。"""
import struct
import unittest
from gimbal_driver import AxisConfig, Gimbal
from gimbal_driver import protocol as p


class FakeTransport:
    """模拟驱动器；记录全部发包，按配置返回寄存器及写反馈。"""
    def __init__(self):
        self.sent = []
        self.values = {(1, 8): 1250, (2, 8): -700}
        self.closed = False

    def transact(self, motor_id, payload, matches):
        self.sent.append((motor_id, payload))
        if payload[0] in (0x43, 0x4B):
            address = int.from_bytes(payload[1:3], 'big')
            width = 4 if payload[0] == 0x43 else 2
            value = self.values.get((motor_id, address), 0)
            reply = payload[:4] + value.to_bytes(width, 'big', signed=True).ljust(4, b'\0')
        else:
            reply = bytes.fromhex('2A 01 E2 40 01 59 00 4E')
        assert matches(reply)
        return reply

    def close(self):
        self.closed = True


class ProtocolTests(unittest.TestCase):
    def test_read_vectors(self):
        self.assertEqual(p.read_register(4, 2).hex(), '4b00040000000000')
        self.assertEqual(p.read_register(8).hex(), '4300080000000000')

    def test_write_vectors(self):
        self.assertEqual(p.write_register(0x60, 2).hex(), '2b00600000020000')
        self.assertEqual(p.write_register(0x23, -18045, 4, True).hex(), '23002300ffffb983')

    def test_pv_vector_and_speed_units(self):
        self.assertEqual(p.position_velocity(-360, 150).hex(), '24ffff7360009600')
        self.assertEqual(p.position_velocity(360, 60).hex(), '2400008ca0003c00')

    def test_negative_position(self):
        self.assertEqual(p.parse_register(bytes.fromhex('43 00 08 00 FF FF B9 83'), 8, signed=True), -18045)

    def test_negative_velocity(self):
        self.assertEqual(p.parse_register(bytes.fromhex('43 00 06 00 FF FF 3C 99'), 6, signed=True), -50023)

    def test_feedback_scaling(self):
        f = p.parse_feedback(bytes.fromhex('2A 01 E2 40 01 59 00 4E'))
        self.assertEqual((f.position_deg, f.velocity_rpm, f.current_a), (1234.56, 345, 0.78))

    def test_feedback_sign_extension(self):
        f = p.parse_feedback(bytes.fromhex('2A FF 73 60 FF FE FF 9C'))
        self.assertEqual((f.position_deg, f.velocity_rpm, f.current_a), (-360, -2, -1))
        self.assertEqual(p.parse_feedback(bytes.fromhex('2A 80 00 00 00 00 00 00')).position_deg, -83886.08)

    def test_reject_bad_reply(self):
        for payload in [b'', bytes(8), bytes.fromhex('43 00 06 00 00 00 00 00')]:
            with self.assertRaises(p.ProtocolError):
                p.parse_register(payload, 8)

    def test_invalid_commands(self):
        for speed in [-1, 0, 10001, 1.5, True]:
            with self.assertRaises(p.ProtocolError):
                p.position_velocity(0, speed)
        for angle in [float('nan'), float('inf'), 11796481]:
            with self.assertRaises(p.ProtocolError):
                p.position_velocity(angle, 1)
        for motor_id in [0, 128, True]:
            with self.assertRaises(p.ProtocolError):
                p.node_id(motor_id)


class GimbalTests(unittest.TestCase):
    def setUp(self):
        self.transport = FakeTransport()
        self.gimbal = Gimbal(self.transport, AxisConfig(1, -90, 90), AxisConfig(2, -30, 30, direction=-1))

    def test_constructor_no_io(self):
        self.assertEqual(self.transport.sent, [])

    def test_read_positions_is_read_only(self):
        self.assertEqual(self.gimbal.positions(), {'yaw': 12.5, 'pitch': 7.0})
        self.assertTrue(all(frame[0] == 0x43 for _, frame in self.transport.sent))

    def test_transform_and_limit(self):
        cfg = AxisConfig(1, -30, 30, direction=-1, gear_ratio=2, zero_offset_deg=15)
        self.assertEqual(cfg.command(10), (-5, 5))
        self.assertEqual(cfg.logical_position(-5), 10)
        with self.assertRaises(ValueError):
            cfg.command(31)

    def test_enable_seeds_current_positions(self):
        self.gimbal.enable()
        writes = [(node, data) for node, data in self.transport.sent if data[0] not in (0x43, 0x4B)]
        self.assertEqual(writes[1], (1, p.position_velocity(12.5, 5)))
        self.assertEqual(writes[3], (2, p.position_velocity(-7, 5)))
        self.assertEqual(writes[-2][1], p.write_register(0xA2, 1))
        self.assertEqual(writes[-1][1], p.write_register(0xA2, 1))

    def test_fault_blocks_all_writes(self):
        self.transport.values[2, 0xC] = 0x40
        with self.assertRaises(RuntimeError):
            self.gimbal.enable()
        self.assertTrue(all(data[0] == 0x43 for _, data in self.transport.sent))

    def test_enable_holds_outside_soft_limit_and_still_checks_motion_targets(self):
        self.transport.values[2, 0x0008] = 9247
        self.assertEqual(self.gimbal.positions()['pitch'], -92.47)

        self.gimbal.enable()
        self.assertIn((2, p.position_velocity(92.47, 5)), self.transport.sent)
        self.assertEqual(self.transport.sent[-1], (2, p.write_register(0x00A2, 1)))

        before = len(self.transport.sent)
        with self.assertRaises(ValueError):
            self.gimbal.set_pitch(-31)
        self.assertEqual(len(self.transport.sent), before)
        self.gimbal.set_pitch(-30)
        self.assertEqual(self.transport.sent[-1], (2, p.position_velocity(30, 5)))

    def test_move_requires_enable(self):
        with self.assertRaises(RuntimeError):
            self.gimbal.set_yaw(10)
        self.assertEqual(self.transport.sent, [])

    def test_yaw_and_pitch(self):
        self.gimbal.enable()
        self.gimbal.set_yaw(20)
        self.assertEqual(self.transport.sent[-1], (1, p.position_velocity(20, 5)))
        self.gimbal.set_pitch(10)
        self.assertEqual(self.transport.sent[-1], (2, p.position_velocity(-10, 5)))

    def test_invalid_second_axis_sends_nothing(self):
        self.gimbal.enable()
        before = len(self.transport.sent)
        with self.assertRaises(ValueError):
            self.gimbal.move(yaw=10, pitch=31)
        self.assertEqual(len(self.transport.sent), before)

    def test_home_is_motion_not_origin_write(self):
        self.gimbal.enable()
        self.gimbal.reset()
        self.assertEqual(self.transport.sent[-2:], [(1, p.position_velocity(0, 5)), (2, p.position_velocity(0, 5))])

    def test_close_does_not_release_motor(self):
        self.gimbal.close()
        self.assertTrue(self.transport.closed)
        self.assertEqual(self.transport.sent, [])

    def test_duplicate_ids(self):
        with self.assertRaises(ValueError):
            Gimbal(self.transport, AxisConfig(1, -10, 10), AxisConfig(1, -10, 10))

    def test_wait_success_and_timeout(self):
        self.gimbal.wait_until_reached({'yaw': 12.5}, poll_interval_s=0.001)
        with self.assertRaises(TimeoutError):
            self.gimbal.wait_until_reached({'yaw': 20}, timeout_s=0.01, poll_interval_s=0.001)

    def test_wait_checks_fault(self):
        self.transport.values[1, 0xC] = 0x800
        with self.assertRaises(RuntimeError):
            self.gimbal.wait_until_reached({'yaw': 12.5})


if __name__ == '__main__':
    unittest.main()
