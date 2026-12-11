#!/usr/bin/env bash
# 在任意目录启动；使用系统 Python，以匹配 apt 安装的 Humble rclpy。
set -e

ensure_can0() {
    local link state
    link="$(ip -j -details link show dev can0)"
    state="$(/usr/bin/python3 -c '
import json
import sys

link, = json.load(sys.stdin)
info = link.get("linkinfo", {})
if info.get("info_kind") != "can":
    raise SystemExit("can0 不是 SocketCAN 接口")
config = info.get("info_data", {})
bitrate = config.get("bittiming", {}).get("bitrate")
state = config.get("state")
ready = ("UP" in link.get("flags", []) and bitrate == 1000000
         and state in ("ERROR-ACTIVE", "ERROR-WARNING", "ERROR-PASSIVE"))
print("ready" if ready else "configure")
' <<< "$link")"
    if [[ "$state" == ready ]]; then
        return
    fi

    echo "正在配置 can0（1 Mbps）……"
    sudo -n /usr/sbin/ip link set dev can0 down
    sudo -n /usr/sbin/ip link set dev can0 type can bitrate 1000000
    sudo -n /usr/sbin/ip link set dev can0 up
}

dry_run=false
for arg in "$@"; do
    case "$arg" in
        dry_run:=[Tt][Rr][Uu][Ee]|--param=dry_run:=[Tt][Rr][Uu][Ee]) dry_run=true ;;
    esac
done
if [[ "$dry_run" == false ]]; then
    ensure_can0
fi

source /opt/ros/humble/setup.bash
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
# 节点启动时使能两轴并回到配置的逻辑零位，随后继续提供 ROS 2 接口。
exec /usr/bin/python3 "$SCRIPT_DIR/ros2_gimbal.py" "$@"
