"""单个 JC 驱动器封装。不提供力矩控制或 ROS 接口。"""
from . import protocol as p


class JCMotor:
    def __init__(self, transport, motor_id):
        self.transport = transport
        self.motor_id = p.node_id(motor_id)

    def read(self, address, width=4, signed=False):
        request = p.read_register(address, width)
        reply = self.transport.transact(self.motor_id, request,
                                        lambda data: data[:4] == request[:4])
        return p.parse_register(reply, address, width, signed)

    def _write(self, request):
        reply = self.transport.transact(self.motor_id, request, lambda data: data[0] == 0x2A)
        return p.parse_feedback(reply)

    def position(self):
        """读取完整 32 位位置，单位°；避免写回复 24 位位置的范围限制。"""
        return self.read(0x0008, signed=True) / 100

    def velocity(self):
        return self.read(0x0006, signed=True) / 100

    def errors(self):
        """返回故障位掩码；多个故障可能同时置位。"""
        return self.read(0x000C)

    def status(self):
        """各字段由独立读取组成，不是同一时刻的原子快照。"""
        return dict(position_deg=self.position(), velocity_rpm=self.velocity(),
                    voltage_v=self.read(0x0004, 2) / 10, errors=self.errors(),
                    driver_temperature_c=self.read(0x000A, 2) / 10)

    def set_position_mode(self):
        """选用模式 2：位置梯形轨迹，使 PV 的速度字段生效。"""
        return self._write(p.write_register(0x0060, 2))

    def move_to(self, motor_degrees, speed_rpm):
        return self._write(p.position_velocity(motor_degrees, speed_rpm))

    def idle(self):
        """退出闭环，电机不再主动保持位置；重力负载可能下落。"""
        return self._write(p.write_register(0x00A0, 1))

    def enable(self):
        """进入闭环，要求电机已经完成校准。"""
        return self._write(p.write_register(0x00A2, 1))
