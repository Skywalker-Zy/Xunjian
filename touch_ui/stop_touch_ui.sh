#!/usr/bin/env bash
set -euo pipefail

# One-command SSH stop for touch_ui:
# 1. Stop any running scan/camera child processes first
# 2. Park hardware safely (lift -> 1.40 m, gimbal -> 0/0 deg) if drivers are online
# 3. Gracefully stop touch_ui and all remaining lift/gimbal/camera processes

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)

stop_pattern() {
    local sig="$1"
    local pattern="$2"
    local wait_steps="${3:-25}"
    local pids=()
    while read -r pid; do
        [[ -n "$pid" && "$pid" != "$$" ]] && pids+=("$pid")
    done < <(pgrep -f "$pattern" || true)

    if ((${#pids[@]} == 0)); then
        return 0
    fi

    kill "-$sig" "${pids[@]}" 2>/dev/null || true
    for _ in $(seq 1 "$wait_steps"); do
        local alive=false
        for pid in "${pids[@]}"; do
            if kill -0 "$pid" 2>/dev/null; then
                alive=true
                break
            fi
        done
        if [[ "$alive" == false ]]; then
            return 0
        fi
        sleep 0.2
    done

    for pid in "${pids[@]}"; do
        if kill -0 "$pid" 2>/dev/null; then
            kill -KILL "$pid" 2>/dev/null || true
        fi
    done
}

# Step 1: Clear any active scan/QR processes first so they release the camera and stop commanding motors
if pgrep -f "robot_control/src/scan_left_qr\.py|camera/scan_qr\.py" >/dev/null 2>&1; then
    echo "[1/3] 正在停止残留扫码进程..."
    stop_pattern INT "robot_control/src/scan_left_qr\.py" 25
    stop_pattern INT "camera/scan_qr\.py" 20
else
    echo "[1/3] 无残留扫码进程。"
fi

# Step 2: Park lift & gimbal safely while their ROS 2 drivers are still running
if pgrep -f "lift/lift_ros2\.py|gimbal/ros2_gimbal\.py" >/dev/null 2>&1; then
    echo "[2/3] 正在复位伸缩杆与云台..."
    set +u
    source /opt/ros/humble/setup.bash
    set -u
    export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    /usr/bin/python3 "$script_dir/core/park_and_wait.py" || true
else
    echo "[2/3] 伸缩杆与云台未运行，跳过复位。"
fi

# Step 3: Stop touch_ui and all hardware driver processes cleanly
echo "[3/3] 正在关闭 touch_ui 与外设驱动..."
ui_pids=()
if [[ -r /tmp/touch_ui.lock ]]; then
    lock_pid=$(tr -dc '0-9' < /tmp/touch_ui.lock || true)
    if [[ -n "$lock_pid" ]] && kill -0 "$lock_pid" 2>/dev/null; then
        ui_pids+=("$lock_pid")
    fi
fi
while read -r pid; do
    [[ -n "$pid" && "$pid" != "$$" ]] && ui_pids+=("$pid")
done < <(pgrep -f "touch_ui/main\.py" || true)

if ((${#ui_pids[@]} > 0)); then
    mapfile -t ui_pids < <(printf '%s\n' "${ui_pids[@]}" | sort -u)
    kill -TERM "${ui_pids[@]}" 2>/dev/null || true
    for _ in $(seq 1 25); do
        alive=false
        for pid in "${ui_pids[@]}"; do
            if kill -0 "$pid" 2>/dev/null; then
                alive=true
                break
            fi
        done
        [[ "$alive" == false ]] && break
        sleep 0.2
    done
    for pid in "${ui_pids[@]}"; do
        if kill -0 "$pid" 2>/dev/null; then
            kill -KILL "$pid" 2>/dev/null || true
        fi
    done
fi

stop_pattern TERM "robot_control/src/init_lift_gimbal\.sh" 15
stop_pattern TERM "lift/lift_ros2\.py" 15
stop_pattern TERM "gimbal/ros2_gimbal\.py" 15
rm -f /dev/shm/touch_ui_preview.jpg

echo "全部清理、复位并退出完成。"
