#!/usr/bin/env bash
set -euo pipefail

workspace=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
lift_pid=
gimbal_pid=

stop_nodes() {
    if [[ -n "$lift_pid" ]]; then
        kill -TERM "$lift_pid" 2>/dev/null || true
    fi
    if [[ -n "$gimbal_pid" ]]; then
        kill -TERM "$gimbal_pid" 2>/dev/null || true
    fi
    if [[ -n "$lift_pid" ]]; then
        wait "$lift_pid" 2>/dev/null || true
    fi
    if [[ -n "$gimbal_pid" ]]; then
        wait "$gimbal_pid" 2>/dev/null || true
    fi
}

trap stop_nodes EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

bash "$workspace/lift/run_lift_ros2.sh" &
lift_pid=$!
bash "$workspace/gimbal/run_camera_gimbal_ros2.sh" &
gimbal_pid=$!

# Stop the other node as soon as either launcher exits.
wait -n "$lift_pid" "$gimbal_pid"
