#!/usr/bin/env python3
"""通过 ROS 话题验证顶部云台的软件后端。"""
import json
import os
import time
from unittest.mock import patch

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Empty, String

from ros2_gimbal import GimbalNode, ROOT, SimulatedGimbal

BASE = '/robot/cameras/top'


def main():
    os.environ['ROS_DOMAIN_ID'] = '166'
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    config = ROOT / 'lib' / 'config.example.json'
    rclpy.init(args=['--ros-args', '-p', 'dry_run:=true', '-p', f'config_file:={config}',
                    '-p', 'motion_timeout_s:=1.0'])
    executor = SingleThreadedExecutor()
    controller = None
    client = None
    try:
        startup_calls = []
        original_move = SimulatedGimbal.move

        def record_startup_move(backend, **targets):
            startup_calls.append(targets)
            original_move(backend, **targets)

        with patch.object(SimulatedGimbal, 'enable', lambda backend: startup_calls.append('enable')), \
                patch.object(SimulatedGimbal, 'move', record_startup_move):
            controller = GimbalNode()
        assert controller.dry_run and controller.enabled
        assert startup_calls == ['enable', {'yaw': 0.0, 'pitch': 0.0}]
        client = Node('gimbal_interface_test')
        executor.add_node(controller)
        executor.add_node(client)

        def spin_until(predicate, label, timeout=8):
            deadline = time.monotonic() + timeout
            while True:
                result = predicate()
                if result:
                    return result
                if time.monotonic() >= deadline:
                    raise AssertionError(f'等待超时：{label}')
                executor.spin_once(timeout_sec=0.05)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        angles = {}
        status = []
        client.create_subscription(
            String, f'{BASE}/angles', lambda msg: angles.update(json.loads(msg.data)), qos)
        client.create_subscription(
            String, f'{BASE}/task_status', lambda msg: status.append(json.loads(msg.data)), qos)
        angle_pub = client.create_publisher(String, f'{BASE}/set_angles', 10)
        enable_pub = client.create_publisher(Bool, f'{BASE}/enable', 10)
        home_pub = client.create_publisher(Empty, f'{BASE}/home', 10)
        project_topics = {name for name, _ in controller.get_topic_names_and_types()
                          if name.startswith(f'{BASE}/')}
        assert project_topics == {f'{BASE}/{name}' for name in
                                  ('angles', 'task_status', 'set_angles', 'enable', 'home')}
        assert f'{BASE}/home' not in {name for name, _ in controller.get_service_names_and_types()}
        spin_until(lambda: all(pub.get_subscription_count() for pub in
                               (angle_pub, enable_pub, home_pub)), '输入话题发现')

        def wait_status(state, *, after=0, **criteria):
            def find():
                return next((item for item in status[after:] if item['state'] == state
                             and all(item[key] == value for key, value in criteria.items())), None)

            return spin_until(find, f'任务状态 {criteria} {state}')

        def send_angles(request_id, **targets):
            angle_pub.publish(String(data=json.dumps(dict(request_id=request_id, **targets))))

        startup = wait_status('succeeded', kind='startup_home')
        assert startup['enabled'] and startup['targets'] == {'yaw': 0.0, 'pitch': 0.0}
        wait_status('running', task_id=startup['task_id'])

        with patch.object(controller.backend, 'move', wraps=controller.backend.move) as move:
            send_angles('both', yaw=10, pitch=-8)
            result = wait_status('succeeded', request_id='both')
            assert result['targets'] == {'yaw': 10.0, 'pitch': -8.0}
            move.assert_called_once_with(yaw=10.0, pitch=-8.0)
            spin_until(lambda: angles == {'yaw': 10.0, 'pitch': -8.0}, '两轴合并角度反馈')

            move.reset_mock()
            send_angles('yaw-only', yaw=15, pitch=None)
            wait_status('succeeded', request_id='yaw-only')
            move.assert_called_once_with(yaw=15.0)
            spin_until(lambda: angles == {'yaw': 15.0, 'pitch': -8.0}, '只更新 yaw')

            move.reset_mock()
            send_angles('pitch-only', pitch=-10)
            wait_status('succeeded', request_id='pitch-only')
            move.assert_called_once_with(pitch=-10.0)
            spin_until(lambda: angles == {'yaw': 15.0, 'pitch': -10.0}, '只更新 pitch')

            move.reset_mock()
            send_angles('clamp-pitch', yaw=5, pitch=40)
            applied = wait_status('succeeded', request_id='clamp-pitch')
            assert applied['requested_targets'] == {'yaw': 5.0, 'pitch': 40.0}
            assert applied['targets'] == {'yaw': 5.0, 'pitch': 30.0}
            assert applied['clamped_axes'] == ['pitch']
            move.assert_called_once_with(yaw=5.0, pitch=30.0)
            move.reset_mock()

            send_angles('clamp-yaw', yaw=-200, pitch=None)
            applied = wait_status('succeeded', request_id='clamp-yaw')
            assert applied['targets'] == {'yaw': -90.0}
            assert applied['clamped_axes'] == ['yaw']
            move.assert_called_once_with(yaw=-90.0)
            spin_until(lambda: angles == {'yaw': -90.0, 'pitch': 30.0}, '限幅单轴反馈')
            move.reset_mock()
            send_angles('empty', yaw=None, pitch=None)
            wait_status('rejected', request_id='empty')
            send_angles('nan', yaw=float('nan'))
            wait_status('rejected', request_id='nan')
            move.assert_not_called()

        # 到位仍要求速度足够低，且任务超时会反馈失败。
        with patch.object(controller.backend, 'checked_velocity', return_value=2.0):
            send_angles('timeout', yaw=6)
            wait_status('running', request_id='timeout')
            controller.backend.angles['yaw'] = 4.5
            wait_status('failed', request_id='timeout')
        assert not controller.fault

        # 接受新目标时终结旧任务，并为两个任务提供独立的状态。
        with patch.object(controller.backend, 'checked_velocity', return_value=2.0):
            send_angles('old', yaw=9)
            wait_status('running', request_id='old')
            send_angles('new', pitch=-7)
            wait_status('cancelled', request_id='old')
            wait_status('running', request_id='new')
        wait_status('succeeded', request_id='new')

        after = len(status)
        home_pub.publish(Empty())
        wait_status('succeeded', kind='home', after=after)
        spin_until(lambda: angles == {'yaw': 0.0, 'pitch': 0.0}, '手动回零')
        enable_pub.publish(Bool(data=False))
        disabled = wait_status('succeeded', kind='disable')
        assert disabled['enabled'] is False
        send_angles('disabled', pitch=4)
        wait_status('rejected', request_id='disabled')
        enable_pub.publish(Bool(data=True))
        wait_status('succeeded', kind='enable')

        with patch.object(controller.backend, 'checked_velocity', side_effect=OSError('模拟 CAN 故障')):
            send_angles('fault-test', yaw=1)
            failure = wait_status('failed', request_id='fault-test')
        assert '模拟 CAN 故障' in failure['message'] and not failure['enabled']
        print('顶部云台 5 个话题测试通过')
        return 0
    finally:
        executor.shutdown()
        if client is not None:
            client.destroy_node()
        if controller is not None:
            controller.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
