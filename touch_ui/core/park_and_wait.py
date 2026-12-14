#!/usr/bin/python3
"""Send safe park commands (lift 1.40 m, gimbal 0/0 deg) and wait for completion."""

import json
import sys
import time
from uuid import uuid4

try:
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
except Exception as exc:
    print(f"跳过复位：ROS 2 不可用 ({exc})", flush=True)
    sys.exit(0)


PREFIX = "/robot/cameras/top"
PARK_HEIGHT_M = 1.40
DISCOVERY_TIMEOUT_S = 2.0
PARK_TIMEOUT_S = 35.0


def main():
    rclpy.init(args=[])
    node = rclpy.create_node("touch_ui_park_helper")
    try:
        events_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        status_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        lift_pub = node.create_publisher(String, f"{PREFIX}/set_height", events_qos)
        gimbal_pub = node.create_publisher(String, f"{PREFIX}/set_angles", events_qos)

        lift_req = f"stop-park-lift-{uuid4().hex[:8]}"
        gimbal_req = f"stop-park-gimbal-{uuid4().hex[:8]}"
        lift_reply = None
        gimbal_reply = None

        def on_lift(msg):
            nonlocal lift_reply
            try:
                data = json.loads(msg.data)
            except ValueError:
                return
            if isinstance(data, dict) and data.get("request_id") == lift_req:
                if data.get("state") in ("succeeded", "failed", "rejected", "cancelled"):
                    lift_reply = data

        def on_gimbal(msg):
            nonlocal gimbal_reply
            try:
                data = json.loads(msg.data)
            except ValueError:
                return
            if isinstance(data, dict) and data.get("request_id") == gimbal_req:
                if data.get("state") in ("succeeded", "failed", "rejected", "cancelled"):
                    gimbal_reply = data

        node.create_subscription(String, f"{PREFIX}/at_target", on_lift, events_qos)
        node.create_subscription(String, f"{PREFIX}/task_status", on_gimbal, status_qos)

        # Brief discovery window to see which drivers are currently alive
        disc_end = time.monotonic() + DISCOVERY_TIMEOUT_S
        while time.monotonic() < disc_end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if lift_pub.get_subscription_count() > 0 and gimbal_pub.get_subscription_count() > 0:
                break

        has_lift = lift_pub.get_subscription_count() > 0
        has_gimbal = gimbal_pub.get_subscription_count() > 0
        if not has_lift and not has_gimbal:
            print("未检测到在线的伸缩杆/云台节点，跳过复位。", flush=True)
            return 0

        targets = []
        if has_gimbal:
            gimbal_pub.publish(
                String(data=json.dumps({"yaw": 0.0, "pitch": 0.0, "request_id": gimbal_req}))
            )
            targets.append("云台归中(0°/0°)")
        if has_lift:
            lift_pub.publish(
                String(data=json.dumps({"height_m": PARK_HEIGHT_M, "request_id": lift_req}))
            )
            targets.append(f"伸缩杆回零({PARK_HEIGHT_M:.2f}m)")

        print("正在执行复位：" + "、".join(targets) + "...", flush=True)

        deadline = time.monotonic() + PARK_TIMEOUT_S
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            lift_done = (not has_lift) or (lift_reply is not None)
            gimbal_done = (not has_gimbal) or (gimbal_reply is not None)
            if lift_done and gimbal_done:
                break

        if has_gimbal:
            st = gimbal_reply.get("state") if gimbal_reply else "timeout"
            print(f"  云台复位状态：{st}", flush=True)
        if has_lift:
            st = lift_reply.get("state") if lift_reply else "timeout"
            print(f"  伸缩杆复位状态：{st}", flush=True)
        return 0
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
