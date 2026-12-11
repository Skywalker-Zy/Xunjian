"""\u4f38\u7f29\u6746\u9a71\u52a8\u6d4b\u8bd5\uff1a\u901f\u5ea6\u3001\u4f4d\u7f6e\u3001\u56de\u96f6\u3001\u8bfb\u4f4d\u7f6e\u3001\u7d27\u6025\u505c\u6b62\u3002"""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lib import ModbusRTU, MotorDriver, Lift, LiftConfig, Direction

PORT = "/dev/robot_lift"
SLAVE_ID = 1
NEGATIVE_LIMIT_BIT = 0
RETRACT_DIRECTION = Direction.CCW
EXTEND_DIRECTION = Direction.CW
COUNTS_PER_MM = 1.0


def choose_direction():
    value = input("\u65b9\u5411\uff1a1=\u56de\u7f29\uff08\u8d1f\u65b9\u5411\uff09, 2=\u4f38\u51fa\uff08\u6b63\u65b9\u5411\uff09: ").strip()
    return RETRACT_DIRECTION if value == "1" else EXTEND_DIRECTION


def main():
    bus = ModbusRTU(PORT, 115200, SLAVE_ID, timeout=0.5)
    driver = MotorDriver(bus, NEGATIVE_LIMIT_BIT)
    lift = Lift(driver, LiftConfig(negative_limit_bit=NEGATIVE_LIMIT_BIT, retract_direction=RETRACT_DIRECTION, extend_direction=EXTEND_DIRECTION, counts_per_mm=COUNTS_PER_MM))
    with bus:
        print("\u5df2\u8fde\u63a5\u9a71\u52a8\u5668\u3002")
        while True:
            print("\n\u8bf7\u9009\u62e9\uff1a")
            print("  1 - \u901f\u5ea6\u6a21\u5f0f\u6d4b\u8bd5\uff08\u70b9\u52a8\uff09")
            print("  2 - \u4f4d\u7f6e\u6a21\u5f0f\u6d4b\u8bd5\uff08\u9ed8\u8ba4200 rpm\uff09")
            print("  3 - \u56de\u8d1f\u9650\u4f4d\u5e76\u8bbe\u7f6e0\u70b9")
            print("  4 - \u8bfb\u53d6\u5f53\u524d\u4f4d\u7f6e")
            print("  5 - \u7acb\u5373\u505c\u6b62")
            print("  q - \u9000\u51fa")
            choice = input("\u8bf7\u8f93\u5165\u9009\u9879: ").strip().lower()
            try:
                if choice == "1":
                    direction = choose_direction()
                    text = input("\u901f\u5ea6 rpm\uff08\u9ed8\u8ba410\uff09: ").strip()
                    rpm = float(text) if text else 10.0
                    driver.direct_speed(direction, rpm, True)
                    print(f"\u901f\u5ea6\u6a21\u5f0f\u5df2\u542f\u52a8\uff1a{rpm} rpm\uff0c\u8bf7\u7528\u9009\u98795\u505c\u6b62")
                elif choice == "2":
                    text = input("\u76ee\u6807\u4f4d\u7f6e\uff08\u9a71\u52a8\u5668\u8ba1\u6570\uff09: ").strip()
                    target = int(text)
                    text = input("\u8fd0\u884c\u901f\u5ea6 rpm\uff08\u9ed8\u8ba4200\uff09: ").strip()
                    rpm = float(text) if text else 200.0
                    driver.set_speed(rpm)
                    driver.set_absolute_position(target)
                    print(f"\u4f4d\u7f6e\u6307\u4ee4\u5df2\u53d1\u9001\uff1a\u76ee\u6807={target}\uff0c\u901f\u5ea6={rpm} rpm")
                elif choice == "3":
                    text = input("\u56de\u96f6\u901f\u5ea6 rpm\uff08\u9ed8\u8ba410\uff09: ").strip()
                    speed = float(text) if text else 10.0
                    lift.reset(approach_rpm=speed, release_rpm=speed)
                    print("\u56de\u96f6\u5b8c\u6210\uff0c\u5f53\u524d\u4f4d\u7f6e\u5df2\u8bbe\u4e3a0")
                elif choice == "4":
                    print(f"\u5f53\u524d\u4f4d\u7f6e: {driver.position()}")
                    print(f"\u8d1f\u9650\u4f4d\u89e6\u53d1: {driver.negative_limit()}")
                elif choice == "5":
                    driver.stop(immediate=True)
                    print("\u5df2\u53d1\u9001\u7acb\u5373\u505c\u6b62\u6307\u4ee4")
                elif choice == "q":
                    driver.stop(immediate=True)
                    print("\u5df2\u505c\u6b62\u5e76\u9000\u51fa")
                    return
                else:
                    print("\u65e0\u6548\u9009\u9879")
            except KeyboardInterrupt:
                driver.stop(immediate=True)
                print("\n\u5df2\u53d1\u9001\u7acb\u5373\u505c\u6b62\u6307\u4ee4")
            except Exception as exc:
                print(f"\u64cd\u4f5c\u5931\u8d25: {type(exc).__name__}: {exc}")


if __name__ == "__main__":
    main()
