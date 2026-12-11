#!/usr/bin/env python3
"""中文交互测试入口。只在用户选择硬件项目后打开 CAN。"""
import json
import math
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))
from gimbal_driver import AxisConfig, Gimbal


def number(prompt, default=None, integer=False):
    """反复提示直到输入有效有限数字；空输入采用显示的默认值。"""
    while True:
        suffix = '' if default is None else f' [{default}]'
        value = input(prompt + suffix + '：').strip()
        try:
            result = (int if integer else float)(value if value else default)
            if not math.isfinite(result):
                raise ValueError()
            return result
        except (ValueError, TypeError, OverflowError):
            print('输入无效，请输入' + ('整数。' if integer else '有限数字。'))


def configure(path):
    """用中文逐项配置；全部校验通过后才保存，不修改示例文件。"""
    existing = path if path.exists() else ROOT / 'config.example.json'
    data = json.loads(existing.read_text(encoding='utf-8-sig'))
    print('\n请按真实硬件填写；方括号是当前值或示例值，回车保留。')
    data['channel'] = input(f"CAN 接口 [{data['channel']}]：").strip() or data['channel']
    for name, label in [('yaw', '水平轴 yaw'), ('pitch', '俯仰轴 pitch')]:
        print('\n' + label)
        cfg = data[name]
        for key, prompt, integer in [
            ('motor_id', '电机 CAN ID（1～127）', True),
            ('direction', '方向（1 或 -1）', True),
            ('gear_ratio', '传动比（直驱为 1）', False),
            ('zero_offset_deg', '逻辑零位对应的电机角度（度）', False),
            ('min_deg', '允许的最小逻辑角度（度）', False),
            ('max_deg', '允许的最大逻辑角度（度）', False),
            ('speed_rpm', '默认电机速度（整数 rpm）', True),
            ('max_speed_rpm', '最大电机速度（整数 rpm）', True),
        ]:
            cfg[key] = number(prompt, cfg[key], integer)
        AxisConfig(**cfg)
    if data['yaw']['motor_id'] == data['pitch']['motor_id']:
        raise ValueError('两轴电机 ID 不能相同，未保存')
    print(json.dumps(data, ensure_ascii=False, indent=2))
    if input('确认这些参数符合实际硬件并保存？输入 y：').strip().lower() != 'y':
        print('未保存。')
        return
    temp = path.with_suffix('.json.tmp')
    temp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    temp.replace(path)
    print('配置已保存。')


def show_status(gimbal):
    for name, item in gimbal.status().items():
        label = '水平轴 yaw' if name == 'yaw' else '俯仰轴 pitch'
        print(f"{label}：角度 {item['logical_position_deg']:.2f}°，"
              f"电机角度 {item['position_deg']:.2f}°，速度 {item['velocity_rpm']:.2f} rpm，"
              f"电压 {item['voltage_v']:.1f} V，温度 {item['driver_temperature_c']:.1f}℃，"
              f"故障 0x{item['errors']:08X}")


def main():
    path = ROOT / 'config.json'
    gimbal = None
    enabled = False
    # 出错/中断后不在同一会话继续发送，以免迟到 ACK 或状态不明导致误操作。
    faulted = False
    try:
        while True:
            print('\n========== 云台测试 ==========')
            print('1. 查看两轴角度和状态\n2. 测试水平轴 yaw\n3. 测试俯仰轴 pitch\n'
                  '4. 两轴回零复位\n5. 运行离线测试（不连接电机）\n6. 设置电机参数\n'
                  '7. 查看当前参数\n0. 退出')
            try:
                choice = input('请输入项目编号：').strip()
                if choice == '0':
                    break
                if choice == '5':
                    code = subprocess.run([sys.executable, '-m', 'unittest', 'discover', '-s', 'tests', '-v'], cwd=ROOT).returncode
                    print('离线测试通过。' if code == 0 else '离线测试失败，请查看上面的错误。')
                    continue
                if choice == '6':
                    if gimbal is not None:
                        print('本次已连接硬件，请退出后重新启动再修改参数。')
                    else:
                        configure(path)
                    continue
                if choice == '7':
                    print(path.read_text(encoding='utf-8-sig') if path.exists() else '尚未配置，请选择 6。')
                    continue
                if choice not in ('1', '2', '3', '4'):
                    print('没有这个项目，请输入 0～7。')
                    continue
                if faulted:
                    print('本次硬件会话已中断，请排查电机状态后退出重启测试程序。')
                    continue
                if not path.exists():
                    print('首次使用请先选择 6，填写真实电机参数。')
                    continue
                if gimbal is None:
                    gimbal = Gimbal.from_config(path)
                if choice == '1':
                    show_status(gimbal)
                    continue
                targets = {'yaw': 0.0, 'pitch': 0.0}
                if choice in ('2', '3'):
                    axis = 'yaw' if choice == '2' else 'pitch'
                    cfg = gimbal.config[axis]
                    targets = {axis: number(f'请输入 {axis} 目标角度（{cfg.min_deg}～{cfg.max_deg}°）')}
                default_speed = min(gimbal.config[name].speed_rpm for name in targets)
                speed = number('电机速度（整数 rpm）', default_speed, True)
                for name, angle in targets.items():
                    gimbal.config[name].command(angle, speed)
                # 只有首次运动需要闭环初始化；之后复用连接，连续测试无需重复使能。
                if not enabled:
                    print('首次运动将使能两轴。请确认参数正确、电机已校准且当前处于空闲。')
                    if input('输入 y 开始本次运动测试：').strip().lower() != 'y':
                        print('已取消。')
                        continue
                    faulted = True
                    gimbal.enable()
                    enabled = True
                    faulted = False
                print('正在运动并等待到位……')
                faulted = True
                gimbal.move(**targets, speed_rpm=speed, wait=True, timeout_s=30)
                faulted = False
                print('已到位。')
            except ValueError as exc:
                print(f'参数错误：{exc}')
            except (OSError, RuntimeError) as exc:
                if gimbal is not None:
                    faulted = True
                print(f'操作失败：{exc}')
                print('请检查 CAN 是否启动及电机连接。已发送的运动不会因报错自动停止。')
    except (EOFError, KeyboardInterrupt):
        print('\n已退出交互。')
    finally:
        if gimbal is not None:
            gimbal.close()
        print('测试程序已退出；关闭通信不会释放电机或停止已发送的运动。')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
