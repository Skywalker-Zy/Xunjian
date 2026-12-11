#!/usr/bin/env python3
"""硬件检查/运动测试入口。默认只读；运动必须显式指定 --allow-motion。"""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gimbal_driver import Gimbal


def main():
    if len(sys.argv) == 1:
        from test_menu import main as menu_main
        return menu_main()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True, help='经核对的 JSON 配置路径')
    parser.add_argument('--allow-motion', action='store_true', help='确认配置、校准及初始空闲状态，允许闭环和运动')
    sub = parser.add_subparsers(dest='action', required=True)
    read = sub.add_parser('read', help='只读状态，可保存当前位置')
    read.add_argument('--save', help='保存 JSON 状态到新文件；不覆盖已有文件')
    move = sub.add_parser('move', help='移动指定轴；未指定的轴保持初始目标')
    move.add_argument('--yaw', type=float)
    move.add_argument('--pitch', type=float)
    move.add_argument('--speed-rpm', type=int, default=None, help='电机端整数 rpm')
    move.add_argument('--timeout', type=float, default=15)
    home = sub.add_parser('home', help='两轴回到配置零位，不修改原点')
    home.add_argument('--speed-rpm', type=int, default=None)
    home.add_argument('--timeout', type=float, default=15)
    args = parser.parse_args()
    if args.action != 'read' and not args.allow_motion:
        parser.error('运动测试需要 --allow-motion；先核实实际电机 ID、方向、零位和范围')
    if args.action == 'move' and args.yaw is None and args.pitch is None:
        parser.error('move 至少指定 --yaw 或 --pitch')
    try:
        # 在 enable 之前检查全部目标，防止输入参数错误仍触发闭环操作。
        with Gimbal.from_config(args.config) as gimbal:
            if args.action == 'read':
                result = gimbal.status()
                print(json.dumps(result, ensure_ascii=False, indent=2))
                if args.save:
                    with open(args.save, 'x', encoding='utf-8') as f:
                        json.dump(result, f, ensure_ascii=False, indent=2)
                return 0
            import math
            if not math.isfinite(args.timeout) or args.timeout <= 0:
                raise ValueError('timeout 必须是有限正数')
            targets = {'yaw': 0.0, 'pitch': 0.0} if args.action == 'home' else {
                name: value for name, value in [('yaw', args.yaw), ('pitch', args.pitch)] if value is not None}
            for name, value in targets.items():
                gimbal.config[name].command(value, args.speed_rpm)
            gimbal.enable()
            gimbal.move(**targets, speed_rpm=args.speed_rpm, wait=True, timeout_s=args.timeout)
            print(json.dumps(gimbal.positions(), ensure_ascii=False, indent=2))
            print('已到位；关闭通信后驱动器继续保持闭环。')
        return 0
    except (OSError, RuntimeError, ValueError) as exc:
        print(f'失败：{exc}', file=sys.stderr)
        if args.action != 'read':
            print('运动命令可能已执行；本脚本没有自动释放电机或重发命令。', file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print('已中断等待并关闭通信；电机不会因此自动停止。', file=sys.stderr)
        return 130


if __name__ == '__main__':
    raise SystemExit(main())
