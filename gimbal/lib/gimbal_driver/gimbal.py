"""云台逻辑坐标封装：独立 yaw/pitch、双轴运动、回零与到位等待。"""
from dataclasses import dataclass
import json
import math
from pathlib import Path
import threading
import time
from .motor import JCMotor
from .protocol import node_id, position_velocity
from .transport import SocketCanTransport


@dataclass(frozen=True)
class AxisConfig:
    """逻辑角度与驱动器角度的关系：

    motor_deg = zero_offset_deg + direction * gear_ratio * logical_deg
    zero_offset_deg 是驱动器坐标下的机械零位，不会写入驱动器原点。
    gear_ratio 是电机转角/云台转角；直驱设为 1。
    min_deg/max_deg 是云台逻辑角度范围；不能替代硬件限位。
    speed_rpm/max_speed_rpm 是电机端转速，不是云台角速度。
    """
    motor_id: int
    min_deg: float
    max_deg: float
    direction: int = 1
    gear_ratio: float = 1.0
    zero_offset_deg: float = 0.0
    speed_rpm: int = 5
    max_speed_rpm: int = 10

    def __post_init__(self):
        node_id(self.motor_id)
        if type(self.direction) is not int or self.direction not in (-1, 1):
            raise ValueError('direction 必须为 +1 或 -1')
        for value in (self.min_deg, self.max_deg, self.gear_ratio, self.zero_offset_deg):
            if not math.isfinite(value):
                raise ValueError('轴参数必须是有限数')
        if not self.min_deg <= 0 <= self.max_deg or self.min_deg >= self.max_deg:
            raise ValueError('角度范围必须递增并包含回零位置 0°')
        if self.gear_ratio <= 0:
            raise ValueError('gear_ratio 必须大于 0')
        if (type(self.speed_rpm) is not int or type(self.max_speed_rpm) is not int
                or not 1 <= self.speed_rpm <= self.max_speed_rpm <= 10000):
            raise ValueError('速度必须为整数，且 1 <= speed_rpm <= max_speed_rpm <= 10000')
        # 在连接硬件之前验证整个配置范围可以被协议表示。
        self.command(self.min_deg)
        self.command(self.max_deg)

    def logical_position(self, motor_deg):
        return (motor_deg - self.zero_offset_deg) / (self.direction * self.gear_ratio)

    def command(self, angle_deg, speed_rpm=None):
        if not math.isfinite(angle_deg) or not self.min_deg <= angle_deg <= self.max_deg:
            raise ValueError(f'目标 {angle_deg}° 超出范围 [{self.min_deg}, {self.max_deg}]')
        speed = self.speed_rpm if speed_rpm is None else speed_rpm
        if type(speed) is not int or not 1 <= speed <= self.max_speed_rpm:
            raise ValueError(f'速度必须是 1..{self.max_speed_rpm} 的整数 rpm')
        motor_angle = self.zero_offset_deg + self.direction * self.gear_ratio * angle_deg
        position_velocity(motor_angle, speed)
        return motor_angle, speed


def load_config(filename):
    """读取实机和软件测试共用的配置，完成校验后再打开 CAN。"""
    data = json.loads(Path(filename).read_text(encoding='utf-8-sig'))
    if not isinstance(data, dict) or set(data) - {'channel', 'timeout_s', 'yaw', 'pitch'}:
        raise ValueError('配置必须是 JSON 对象，且不能包含未知字段')
    try:
        axes = {axis: AxisConfig(**data[axis]) for axis in ('yaw', 'pitch')}
    except (KeyError, TypeError) as exc:
        raise ValueError(f'轴配置无效：{exc}') from exc
    if axes['yaw'].motor_id == axes['pitch'].motor_id:
        raise ValueError('yaw 与 pitch 的电机 ID 必须不同')
    channel = data.get('channel', 'can0')
    timeout = data.get('timeout_s', 0.3)
    if not isinstance(channel, str) or not channel.strip():
        raise ValueError('channel 必须是非空的 CAN 接口名称')
    if type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout <= 0:
        raise ValueError('timeout_s 必须为有限正数')
    return axes, channel, timeout


class Gimbal:
    """两个轴共享一个 SocketCAN 实例；构造和读取不发送运动指令。

    首次运动前显式调用 enable()。home()/reset() 是回到配置的零位，
    不校准、不修改原点、不重启。close() 仅关闭通信，保持电机原有状态。
    双轴命令按顺序发送，不保证硬件同步；失败时一轴可能已经开始运动。
    """

    def __init__(self, transport, yaw, pitch):
        if yaw.motor_id == pitch.motor_id:
            raise ValueError('yaw 与 pitch 的电机 ID 必须不同')
        self.transport = transport
        self.config = {'yaw': yaw, 'pitch': pitch}
        self.motors = {name: JCMotor(transport, cfg.motor_id) for name, cfg in self.config.items()}
        self._enabled = False
        self._lock = threading.RLock()

    @classmethod
    def from_config(cls, filename):
        """从 JSON 创建连接；CAN 接口需预先配置并启动。"""
        axes, channel, timeout = load_config(filename)
        motor_ids = [axis.motor_id for axis in axes.values()]
        transport = SocketCanTransport(channel, motor_ids, timeout)
        return cls(transport, **axes)

    def positions(self):
        """返回逻辑角度，可由调用方保存；跨重启使用需先验证原点一致性。"""
        with self._lock:
            return {name: self.config[name].logical_position(motor.position())
                    for name, motor in self.motors.items()}

    def checked_velocity(self, axis):
        """读取电机端实时转速（rpm），该轴有驱动器故障时抛出异常。"""
        with self._lock:
            motor = self.motors[axis]
            errors = motor.errors()
            if errors:
                raise RuntimeError(f'{axis} 电机故障位: 0x{errors:08X}')
            return motor.velocity()

    def status(self):
        with self._lock:
            result = {}
            for name, motor in self.motors.items():
                item = motor.status()
                item['logical_position_deg'] = self.config[name].logical_position(item['position_deg'])
                result[name] = item
            return result

    def enable(self):
        """显式准备并进入闭环；调用者必须确认电机已校准且初始处于空闲。

        先读取两轴故障与位置，再设梯形轨迹模式和当前位置目标，最后使能。
        保持目标使用电机当前角度。逻辑软限位由 move() 检查。
        不自动校准，也不自动释放已有闭环。若其他控制器已启动电机，
        应先结束其控制并由操作者安排空闲状态，否则模式切换可能触发运动。
        失败不自动重试或发送释放指令，因为命令可能已执行且负载可能受重力影响。
        """
        with self._lock:
            self._enabled = False
            hold_targets = {}
            for name, motor in self.motors.items():
                errors = motor.errors()
                if errors:
                    raise RuntimeError(f'{name} 电机故障位: 0x{errors:08X}')
                hold_targets[name] = (motor.position(), self.config[name].speed_rpm)
                # 在写入任一驱动器前确认所有保持目标都可用 PV 报文表示。
                position_velocity(*hold_targets[name])
            for name, motor in self.motors.items():
                motor.set_position_mode()
                motor.move_to(*hold_targets[name])
            for motor in self.motors.values():
                motor.enable()
            self._enabled = True

    def move(self, *, yaw=None, pitch=None, speed_rpm=None, wait=False, timeout_s=15.0):
        """发送绝对逻辑角度。None 表示不操作该轴；返回目标角度字典。

        两轴全部通过范围检查后才开始发送，避免参数错误导致部分运动。
        通信失败仍可能造成部分执行；异常不能被理解为电机已经停下。
        wait=False 只等待写反馈，wait=True 额外轮询位置和速度直到到位。
        """
        with self._lock:
            targets = {name: angle for name, angle in [('yaw', yaw), ('pitch', pitch)] if angle is not None}
            if not targets:
                raise ValueError('至少提供 yaw 或 pitch 目标')
            commands = {name: self.config[name].command(angle, speed_rpm) for name, angle in targets.items()}
            if not math.isfinite(timeout_s) or timeout_s <= 0:
                raise ValueError('timeout_s 必须为有限正数')
            if not self._enabled:
                raise RuntimeError('请先显式调用 enable()')
            try:
                for name, args in commands.items():
                    self.motors[name].move_to(*args)
                if wait:
                    self.wait_until_reached(targets, timeout_s=timeout_s)
            except Exception:
                self._enabled = False
                raise
            return targets

    def set_yaw(self, angle_deg, **kwargs):
        return self.move(yaw=angle_deg, **kwargs)

    def set_pitch(self, angle_deg, **kwargs):
        return self.move(pitch=angle_deg, **kwargs)

    def home(self, **kwargs):
        """回到配置的 yaw=0°、pitch=0°。不会更改驱动器零点。"""
        return self.move(yaw=0.0, pitch=0.0, **kwargs)

    def reset(self, **kwargs):
        """回零复位，与 home 等价；不是驱动器重启。"""
        return self.home(**kwargs)

    def wait_until_reached(self, targets, timeout_s=15.0, tolerance_deg=0.3,
                           velocity_tolerance_rpm=0.5, poll_interval_s=0.05):
        """连续两次位置和速度均达标才返回；超时不会自动停机。"""
        for value in (timeout_s, tolerance_deg, poll_interval_s):
            if not math.isfinite(value) or value <= 0:
                raise ValueError('等待参数必须为有限正数')
        if not math.isfinite(velocity_tolerance_rpm) or velocity_tolerance_rpm < 0:
            raise ValueError('速度容差必须是有限非负数')
        if not targets or set(targets) - self.config.keys():
            raise ValueError('目标轴必须为 yaw/pitch，且不能为空')
        for name, target in targets.items():
            self.config[name].command(target)
        with self._lock:
            deadline = time.monotonic() + timeout_s
            stable = 0
            while time.monotonic() < deadline:
                reached = True
                for name, target in targets.items():
                    motor = self.motors[name]
                    errors = motor.errors()
                    if errors:
                        raise RuntimeError(f'{name} 运动中故障: 0x{errors:08X}')
                    position = self.config[name].logical_position(motor.position())
                    speed = motor.velocity()
                    reached &= abs(position - target) <= tolerance_deg and abs(speed) <= velocity_tolerance_rpm
                stable = stable + 1 if reached else 0
                if stable >= 2:
                    return
                time.sleep(min(poll_interval_s, max(0, deadline - time.monotonic())))
            raise TimeoutError('到位等待超时；电机可能仍在运动，未自动发送停机命令')

    def idle(self):
        """显式释放两轴。可能失去重力支撑；不是保持当前位置的急停。"""
        with self._lock:
            self._enabled = False
            for motor in self.motors.values():
                motor.idle()

    def close(self):
        with self._lock:
            self._enabled = False
            self.transport.close()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()
