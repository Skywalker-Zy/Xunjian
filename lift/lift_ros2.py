"""通过 ROS 2 Humble 控制伸缩杆并反馈顶部相机光心高度。"""

# 现场标定值，单位：米。杆在零位时，测量地面到顶部相机光心的高度并填在这里。
# 光心高度 = 伸缩杆长度 + 此偏移。启动时也可用 camera_offset_m 参数覆盖。
CAMERA_OFFSET_M = 1.4
# 高度定位速度和复位范围。复位范围以杆的伸出量计，包含上界。
POSITION_SPEED_RPM = 1000.0
# 0x00CA 的 bit 14:6 表示回零点动速度，方向占用 bit 15。
MAX_HOMING_SPEED_RPM = 511
HOMING_SPEED_RPM = 500.0
RESET_THRESHOLD_M = 0.02

import json
import math
import queue
import sys
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64, String


PREFIX = '/robot/cameras/top'
HEIGHT_COMMAND = f'{PREFIX}/set_height'
AT_TARGET = f'{PREFIX}/at_target'


class LiftNode(Node):
    def __init__(self):
        super().__init__('top_lift_controller')
        defaults = {
            'dry_run': False,
            'serial_port': '/dev/robot_lift',
            'slave_id': 1,
            'baudrate': 115200,
            'serial_timeout_s': 0.5,
            'negative_limit_bit': 0,
            'retract_direction': 'CCW',
            'counts_min': 0,
            'counts_max': 311602,
            'pole_min_m': 0.0,
            'pole_max_m': 0.5,
            'camera_offset_m': CAMERA_OFFSET_M,
            'reset_threshold_m': RESET_THRESHOLD_M,
            'position_speed_rpm': POSITION_SPEED_RPM,
            'homing_speed_rpm': HOMING_SPEED_RPM,
            'homing_timeout_s': 30.0,
            'arrival_timeout_s': 30.0,
            'state_poll_interval_s': 0.05,
            'state_rate_hz': 20.0,
            'startup_home': True,
        }
        self.declare_parameters('', list(defaults.items()))
        self.config = {name: self.get_parameter(name).value for name in defaults}
        self._validate_config()

        state_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        command_qos = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.height_pub = self.create_publisher(Float64, f'{PREFIX}/height', state_qos)
        self.arrival_pub = self.create_publisher(String, AT_TARGET, command_qos)
        self.status_pub = self.create_publisher(
            String, '/robot/command_status', command_qos
        )
        self.create_subscription(String, HEIGHT_COMMAND, self.height_callback, command_qos)
        self.create_timer(1.0 / self.config['state_rate_hz'], self.publish_feedback)

        # 位置快照和指令结果分别传给 ROS 线程。
        self._feedback_lock = threading.Lock()
        self._position = 0 if self.config['dry_run'] else None
        self._commands = queue.Queue()
        self._results = queue.SimpleQueue()
        self._shutdown = threading.Event()
        self._worker = None
        if self.config['startup_home']:
            self._publish_arrival(None, 'pending', '上电回零')
        if self.config['dry_run']:
            if self.config['startup_home']:
                self._publish_arrival(None, 'succeeded', '模拟回零完成')
            self.get_logger().warning('dry_run=true: 串口通信被模拟')
            return

        if self.config['startup_home']:
            self._commands.put((None, None))
        self._worker = threading.Thread(target=self._run_serial, name='lift-serial-worker')
        self._worker.start()

    def _validate_config(self):
        config = self.config
        for name in (
            'serial_timeout_s', 'position_speed_rpm', 'homing_speed_rpm',
            'homing_timeout_s', 'arrival_timeout_s', 'state_poll_interval_s', 'state_rate_hz',
        ):
            if not math.isfinite(config[name]) or config[name] <= 0:
                raise ValueError(f'{name} must be finite and positive')
        for name in ('pole_min_m', 'pole_max_m', 'camera_offset_m', 'reset_threshold_m'):
            if not math.isfinite(config[name]):
                raise ValueError(f'{name} must be finite')
        if config['pole_max_m'] <= config['pole_min_m']:
            raise ValueError('pole_max_m must be greater than pole_min_m')
        if not -(2**31) <= config['counts_min'] < config['counts_max'] < 2**31:
            raise ValueError('counts_min and counts_max must be ordered signed 32-bit values')
        if not 1 <= round(config['homing_speed_rpm']) <= MAX_HOMING_SPEED_RPM:
            raise ValueError(f'homing_speed_rpm must round to 1..{MAX_HOMING_SPEED_RPM} rpm')
        if config['retract_direction'].upper() not in ('CW', 'CCW'):
            raise ValueError('retract_direction must be CW or CCW')

    def _pole_to_count(self, pole):
        config = self.config
        ratio = (pole - config['pole_min_m']) / (config['pole_max_m'] - config['pole_min_m'])
        return round(config['counts_min'] + ratio * (config['counts_max'] - config['counts_min']))

    def _count_to_height(self, count):
        config = self.config
        ratio = (count - config['counts_min']) / (config['counts_max'] - config['counts_min'])
        ratio = max(0.0, min(1.0, ratio))
        pole = config['pole_min_m'] + ratio * (config['pole_max_m'] - config['pole_min_m'])
        return config['camera_offset_m'] + pole

    def _set_position(self, position):
        with self._feedback_lock:
            self._position = position

    def _run_serial(self):
        from lib import Direction, Lift, LiftConfig, ModbusRTU, MotorDriver

        config = self.config
        retract = Direction[config['retract_direction'].upper()]
        extend = Direction.CW if retract == Direction.CCW else Direction.CCW
        bit = config['negative_limit_bit']
        bus = ModbusRTU(
            config['serial_port'], config['baudrate'], config['slave_id'],
            timeout=config['serial_timeout_s'],
        )
        driver = MotorDriver(bus, negative_limit_bit=bit)
        lift = Lift(driver, LiftConfig(
            negative_limit_bit=bit, retract_direction=retract, extend_direction=extend,
        ))
        # 同一时间只执行一条指令，避免上一条指令的 X12 被归给下一条。
        active_command = None
        serial_error = None
        try:
            bus.open()
            self.get_logger().info(f"驱动器串口已连接: {config['serial_port']}")
            while not self._shutdown.is_set():
                try:
                    command = self._commands.get(timeout=config['state_poll_interval_s'])
                except queue.Empty:
                    self._poll_position(driver)
                    continue
                if self._shutdown.is_set():
                    break

                active_command = command
                request_id, target = command
                accepted, reason = self._execute(lift, driver, target)
                self._results.put((request_id, accepted, reason, None if accepted else 'failed'))
                if accepted:
                    try:
                        arrived = self._wait_for_arrival(driver)
                    except TimeoutError as exc:
                        if not self._stop_motion(lift):
                            raise RuntimeError(f'{exc}，且立即停止失败') from exc
                        driver.wait_stopped()
                        self._results.put((request_id, False, str(exc), 'failed'))
                    else:
                        if arrived:
                            self._results.put((request_id, None, '驱动器报告到位', 'succeeded'))
                        else:
                            # 保留当前指令供退出清理时停止电机。
                            break
                active_command = None
        except Exception as exc:
            serial_error = f'串口不可用: {exc}'
            self.get_logger().error(serial_error)
            self._set_position(None)
            if active_command is not None:
                self._results.put((active_command[0], False, serial_error, 'failed'))
        finally:
            if active_command is not None:
                self._stop_motion(lift)
            bus.close()

        # 串口故障后，为排队和随后收到的指令返回带 ID 的失败结果。
        if serial_error is not None:
            while not self._shutdown.is_set():
                try:
                    command = self._commands.get(timeout=0.1)
                except queue.Empty:
                    continue
                if command is not None:
                    self._results.put((command[0], False, serial_error, 'failed'))

    def _execute(self, lift, driver, target):
        if target is not None and not lift.homed:
            return False, '伸缩杆未回零，请先发送最低相机高度'

        config = self.config
        try:
            if target is None:
                if lift.homed:
                    self._approach_homing_threshold(lift, driver)
                self._set_position(None)
                self.get_logger().info(
                    f"开始回负限位并设置 0 点: 速度={config['homing_speed_rpm']:g} rpm, "
                    f"超时={config['homing_timeout_s']:g} s"
                )
                lift.reset(
                    approach_rpm=config['homing_speed_rpm'],
                    release_rpm=config['homing_speed_rpm'],
                    timeout=config['homing_timeout_s'],
                )
                # Lift.reset() 已读取驱动器并验证零点计数为 0。
                self._set_position(0)
                self.get_logger().info('回零完成，位置计数为 0')
                return True, '回零完成'

            lift.set_speed(config['position_speed_rpm'])
            # target 已按统一标定换算成计数，直接提交给驱动器。
            driver.set_absolute_position(target)
            self.get_logger().info(f'位置指令已发送: 目标计数={target}')
            return True, '位置指令已接受'
        except Exception as exc:
            if not self._stop_motion(lift):
                raise RuntimeError(f'{exc}，且立即停止失败') from exc
            reason = str(exc)
            if target is None:
                try:
                    reason += f' (位置计数={driver.position()}, 负限位={driver.negative_limit()})'
                except Exception as read_error:
                    reason += f' (读取回零失败现场时出错: {read_error})'
            self.get_logger().error(f'高度指令执行失败: {reason}')
            return False, reason

    def _approach_homing_threshold(self, lift, driver):
        config = self.config
        threshold = min(config['pole_max_m'], max(config['pole_min_m'], config['reset_threshold_m']))
        target = self._pole_to_count(threshold)
        position = driver.position()
        self._set_position(position)
        if position <= target:
            return

        speed = config['position_speed_rpm']
        self.get_logger().info(f'先定位到复位阈值 {threshold:.3f} m，速度 {speed:g} rpm')
        lift.set_speed(speed)
        driver.set_absolute_position(target)
        if not self._wait_for_arrival(driver, target_count=target):
            raise RuntimeError('等待复位阈值到位时节点退出')

    def _stop_motion(self, lift):
        try:
            lift.stop(immediate=True)
        except Exception as exc:
            if self.context.ok():
                self.get_logger().error(f'立即停止失败: {exc}')
            return False
        return True

    def _poll_position(self, driver):
        try:
            position = driver.position()
        except Exception as exc:
            self._set_position(None)
            self.get_logger().error(f'位置读取失败: {exc}', throttle_duration_sec=1.0)
            return None
        self._set_position(position)
        return position

    def _wait_for_arrival(self, driver, target_count=None):
        deadline = time.monotonic() + self.config['arrival_timeout_s']
        while not self._shutdown.is_set():
            position = self._poll_position(driver)
            try:
                # 两段回零切换前也核对计数，避免将上一条命令的 X12 当作本次到位。
                status = driver.bus.read(driver.STATUS, 2)[0]
                near_target = target_count is None or (
                    position is not None and abs(position - target_count) <= 1
                )
                if status & (1 << 12) and near_target:
                    return True
            except Exception as exc:
                self.get_logger().error(f'到位状态读取失败: {exc}', throttle_duration_sec=1.0)

            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError('等待驱动器 X12 到位超时')
            self._shutdown.wait(min(remaining, self.config['state_poll_interval_s']))
        return False

    def height_callback(self, msg):
        try:
            command = json.loads(msg.data)
        except (ValueError, RecursionError):
            self._publish_status(None, False, '高度指令必须是 JSON 对象')
            return
        if not isinstance(command, dict):
            self._publish_status(None, False, '高度指令必须是 JSON 对象')
            return

        request_id = command.get('request_id')
        if not isinstance(request_id, str) or not request_id.strip():
            self._publish_status(None, False, 'request_id 必须是非空字符串')
            return

        config = self.config
        offset = config['camera_offset_m']
        lower = offset + config['pole_min_m']
        upper = offset + config['pole_max_m']
        height = command.get('height_m')
        if type(height) not in (int, float) or (isinstance(height, float) and not math.isfinite(height)):
            reason = 'height_m 必须是有限数值'
            self._publish_status(request_id, False, reason)
            self._publish_arrival(request_id, 'failed', reason)
            return

        clamped_height = min(upper, max(lower, height))
        # 直接比较光心高度，避免先减偏移带来的浮点边界误差。
        home = clamped_height <= offset + config['reset_threshold_m']
        if home:
            target = None
        elif clamped_height == upper:
            target = config['counts_max']
        elif clamped_height == lower:
            target = config['counts_min']
        else:
            target = self._pole_to_count(clamped_height - offset)
        pending_reason = '等待执行及到位'
        if clamped_height != height:
            pending_reason = f'目标高度已限幅至 {clamped_height:.3f} m，{pending_reason}'
            self.get_logger().info(pending_reason)
        self._publish_arrival(request_id, 'pending', pending_reason)
        if config['dry_run']:
            self._set_position(0 if home else target)
            self._publish_status(request_id, True, '回零完成' if home else 'dry_run模式指令已接受')
            self._publish_arrival(request_id, 'succeeded', '模拟到位')
            return
        self._commands.put((request_id, target))

    def _publish_arrival(self, request_id, state, reason):
        payload = {
            'request_id': request_id,
            'state': state,
            'at_target': state == 'succeeded',
            'reason': reason,
        }
        self.arrival_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _publish_status(self, request_id, accepted, reason):
        stamp = self.get_clock().now().to_msg()
        payload = {
            'topic': HEIGHT_COMMAND,
            'request_id': request_id,
            'accepted': accepted,
            'reason': reason,
            'stamp': {'sec': stamp.sec, 'nanosec': stamp.nanosec},
        }
        self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def publish_feedback(self):
        with self._feedback_lock:
            position = self._position
        if position is not None:
            height = round(self._count_to_height(position), 3)
            self.height_pub.publish(Float64(data=height))
        while True:
            try:
                request_id, accepted, reason, state = self._results.get_nowait()
            except queue.Empty:
                break
            if accepted is not None:
                self._publish_status(request_id, accepted, reason)
            if state is not None:
                self._publish_arrival(request_id, state, reason)

    def destroy_node(self):
        self._shutdown.set()
        self._commands.put(None)
        if self._worker is not None:
            self._worker.join()
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = LiftNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:
        print(f'lift ROS 启动失败: {exc}', file=sys.stderr)
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
