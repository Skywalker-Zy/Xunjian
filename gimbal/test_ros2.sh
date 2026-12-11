#!/usr/bin/env bash
# 一键测试 ROS 接口，不接触 CAN。
set -e
source /opt/ros/humble/setup.bash
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec /usr/bin/python3 "$SCRIPT_DIR/test_ros2.py"
