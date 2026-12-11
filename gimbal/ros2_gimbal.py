#!/usr/bin/env python3
"""ROS 2 Humble 顶部云台节点，启动后自动使能并回到两轴零位。"""
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import sys
import time
from uuid import uuid4

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'lib'))
from gimbal_driver import Gimbal
from gimbal_driver.gimbal import load_config

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import Bool, Empty, String

PREFIX = '/robot/cameras/top'
AXES = ('yaw', 'pitch')
HOME_ANGLES = dict.fromkeys(AXES, 0.0)
ARRIVAL_SAMPLES = 2
ARRIVAL_SPEED_RPM = 0.5


class SimulatedGimbal:
    """软件测试后端，收到目标后立即更新反馈。"""

    def __init__(self, path):
        self.config, _, _ = load_config(path)
        self.angles = dict.fromkeys(self.config, 0.0)

    def enable(self):
        pass

    def move(self, **targets):
        for axis, angle in targets.items():
            self.config[axis].command(angle)
        self.angles.update(targets)

    def positions(self):
        return dict(self.angles)

    def checked_velocity(self, axis):
        return 0.0

    def idle(self):
        pass

    def close(self):
        pass


@dataclass
class Task:
    kind: str
    task_id: str = field(default_factory=lambda: uuid4().hex)
    request_id: str | None = None
    targets: dict[str, float] = field(default_factory=dict)
    requested_targets: dict[str, float] = field(default_factory=dict)
    deadline: float = 0.0
    settled_samples: int = 0


def clamp_targets(config, targets):
    return {axis: min(max(angle, config[axis].min_deg), config[axis].max_deg)
            for axis, angle in targets.items()}


class GimbalNode(Node):
    def __init__(self):
        super().__init__('top_gimbal_controller')
        self.backend = None
        self.enabled = False
        self.fault = ''
        self.active_task = None
        try:
            self.setup()
        except Exception:
            self.destroy_node()
            raise

    def read_only_parameter(self, name, default, description):
        descriptor = ParameterDescriptor(read_only=True, description=description)
        return self.declare_parameter(name, default, descriptor).value

    def setup(self):
        self.dry_run = self.read_only_parameter('dry_run', False, 'true 使用软件后端，不访问 CAN')
        config = self.read_only_parameter(
            'config_file', str(ROOT / 'lib' / 'config.json'), '电机 JSON 配置绝对路径')
        rate = self.read_only_parameter('state_rate_hz', 20.0, '角度反馈目标频率，1～100 Hz')
        self.arrival_tolerance_deg = self.read_only_parameter(
            'arrival_tolerance_deg', 2.0, '逻辑角度到位容差，单位度')
        self.motion_timeout_s = self.read_only_parameter(
            'motion_timeout_s', 15.0, '任务等待到位超时，单位秒')
        if not math.isfinite(rate) or not 1 <= rate <= 100:
            raise ValueError('state_rate_hz 必须在 1～100 Hz')
        for name, value in (('arrival_tolerance_deg', self.arrival_tolerance_deg),
                            ('motion_timeout_s', self.motion_timeout_s)):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} 必须为有限正数')
        if self.get_parameter('use_sim_time').value:
            raise ValueError('实机接口使用系统时间，use_sim_time 必须为 false')
        if self.dry_run and not Path(config).exists():
            config = str(ROOT / 'lib' / 'config.example.json')

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        angle_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                               durability=DurabilityPolicy.TRANSIENT_LOCAL)
        status_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.angle_pub = self.create_publisher(String, f'{PREFIX}/angles', angle_qos)
        self.status_pub = self.create_publisher(String, f'{PREFIX}/task_status', status_qos)
        self.create_subscription(Bool, f'{PREFIX}/enable', self.enable_callback, qos)
        self.create_subscription(String, f'{PREFIX}/set_angles', self.command_callback, qos)
        self.create_subscription(Empty, f'{PREFIX}/home', self.home_callback, qos)
        self.create_timer(1.0 / rate, self.poll)
        self.startup(config)

    def startup(self, config):
        task = Task('startup_home', targets=HOME_ANGLES.copy())
        try:
            self.backend = SimulatedGimbal(config) if self.dry_run else Gimbal.from_config(config)
            self.set_enabled(True)
        except (OSError, RuntimeError, ValueError) as exc:
            self.latch_fault('启动使能', exc, task)
            return
        self.get_logger().info('启动回零：yaw 和 pitch 前往逻辑零位 0°')
        self.start_motion(task)

    def motion_block_reason(self):
        if self.fault:
            return f'云台故障，请排障后重启节点：{self.fault}'
        if not self.enabled:
            return '云台未使能'
        return ''

    def publish_status(self, task, state, message=''):
        payload = {
            'task_id': task.task_id,
            'request_id': task.request_id,
            'kind': task.kind,
            'state': state,
            'targets': task.targets,
            'requested_targets': task.requested_targets,
            'clamped_axes': [axis for axis, angle in task.requested_targets.items()
                             if task.targets.get(axis) != angle],
            'enabled': self.enabled,
            'message': message,
        }
        self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def finish_motion(self, state, message=''):
        task = self.active_task
        self.active_task = None
        if task is not None:
            if task.kind == 'startup_home':
                if state == 'succeeded':
                    self.get_logger().info('启动回零完成：yaw 和 pitch 已到位并停稳')
                else:
                    self.get_logger().warning(f'启动回零未完成（{state}）：{message}')
            self.publish_status(task, state, message)

    def latch_fault(self, operation, exc, task=None):
        self.fault = f'{operation}失败：{exc}'
        self.enabled = False
        active = self.active_task
        self.finish_motion('failed', self.fault)
        if task is not None:
            self.publish_status(task, 'failed', self.fault)
        elif active is None:
            self.publish_status(Task('feedback'), 'failed', self.fault)
        self.get_logger().error(f'{self.fault}。请排障后重启节点，电机不会自动停止')

    def set_enabled(self, enabled):
        if enabled:
            self.backend.enable()
        else:
            self.backend.idle()
        self.enabled = enabled
        self.get_logger().info('云台已使能' if enabled else '云台已失能')

    def enable_callback(self, msg):
        task = Task('enable' if msg.data else 'disable')
        if self.fault:
            self.publish_status(task, 'rejected', self.motion_block_reason())
            return
        if msg.data != self.enabled:
            try:
                self.set_enabled(msg.data)
            except (OSError, RuntimeError, ValueError) as exc:
                self.latch_fault('切换使能', exc, task)
                return
        if not self.enabled:
            self.finish_motion('cancelled', '云台已失能')
        self.publish_status(task, 'succeeded')

    def command_callback(self, msg):
        task = Task('set_angles')
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                raise ValueError('目标必须是 JSON 对象')
            request_id = data.get('request_id')
            if request_id is not None and (not isinstance(request_id, str) or not request_id.strip()):
                raise ValueError('request_id 必须为非空字符串或 null')
            task.request_id = request_id
            if data.keys() - (set(AXES) | {'request_id'}):
                raise ValueError('目标只接受 yaw、pitch 和 request_id')
            for axis in AXES:
                angle = data.get(axis)
                if angle is None:
                    continue
                if type(angle) not in (int, float) or not math.isfinite(angle):
                    raise ValueError(f'{axis} 必须为有限数字或 null')
                task.targets[axis] = float(angle)
            if not task.targets:
                raise ValueError('至少提供一个轴的目标角度')
        except (ValueError, OverflowError) as exc:
            self.publish_status(task, 'rejected', str(exc))
            return
        self.start_motion(task)

    def home_callback(self, msg):
        self.start_motion(Task('home', targets=HOME_ANGLES.copy()))

    def start_motion(self, task):
        if self.active_task is not None and self.active_task.kind == 'startup_home':
            self.publish_status(task, 'rejected', '正在启动回零，请等待两轴到位')
            return
        reason = self.motion_block_reason()
        if reason:
            self.publish_status(task, 'rejected', reason)
            return
        if task.kind == 'set_angles':
            task.requested_targets = task.targets
            task.targets = clamp_targets(self.backend.config, task.requested_targets)

        self.finish_motion('cancelled', f'已被任务 {task.task_id} 替代')
        self.active_task = task
        try:
            # 两轴来自同一任务。驱动库校验后在一轮调用内顺序发送 CAN 帧。
            self.backend.move(**task.targets)
        except (OSError, RuntimeError, ValueError) as exc:
            self.latch_fault('发送角度目标', exc)
            return
        task.deadline = time.monotonic() + self.motion_timeout_s
        self.publish_status(task, 'running')

    def poll(self):
        if self.fault:
            return
        task = self.active_task
        try:
            angles = self.backend.positions()
            self.angle_pub.publish(String(data=json.dumps(angles)))
            if task is None:
                return
            velocities = {axis: self.backend.checked_velocity(axis) for axis in task.targets}
        except (OSError, RuntimeError, ValueError) as exc:
            self.latch_fault('读取云台反馈', exc)
            return

        settled = all(
            abs(angles[axis] - target) <= self.arrival_tolerance_deg
            and abs(velocities[axis]) <= ARRIVAL_SPEED_RPM
            for axis, target in task.targets.items()
        )
        task.settled_samples = task.settled_samples + 1 if settled else 0
        if task.settled_samples == ARRIVAL_SAMPLES:
            self.finish_motion('succeeded')
        elif time.monotonic() >= task.deadline:
            self.finish_motion('failed', '等待到位超时，电机可能仍在运动')

    def destroy_node(self):
        if self.backend is not None:
            self.backend.close()
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    executor = SingleThreadedExecutor()
    try:
        node = GimbalNode()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:
        print(f'云台 ROS 启动失败：{exc}', file=sys.stderr)
        return 1
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
