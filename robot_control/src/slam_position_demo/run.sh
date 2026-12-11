#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
set -u
project=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
# Keep ROS 2's DDS implementation separate from the SDK's bundled Cyclone DDS.
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
binary="$project/build/slam_position"
if (( $# != 0 )); then
    exec "$binary" "$@"
fi

is_mapping_process() {
    local executable
    executable=$(readlink -- "/proc/$1/exe") || return 1
    [[ "$executable" == "$binary" || "$executable" == "$binary (deleted)" ]]
}

exec 9>"$project/build/.slam_position_launch.lock"
if ! flock -w 20 9; then
    echo '等待上一次建图启动超时。' >&2
    exit 1
fi

old_pids=()
while read -r pid; do
    if is_mapping_process "$pid"; then
        echo "正在结束上一个本地建图发布进程 $pid…" >&2
        if kill -TERM "$pid" 2>/dev/null; then
            old_pids+=("$pid")
        elif is_mapping_process "$pid"; then
            echo "无法结束本地建图发布进程 $pid。" >&2
            exit 1
        fi
    fi
done < <(pgrep -u "$UID" -x slam_position || true)

deadline=$((SECONDS + 12))
for pid in "\${old_pids[@]}"; do
    while is_mapping_process "$pid"; do
        if (( SECONDS >= deadline )); then
            echo "本地建图发布进程 $pid 尚未退出，未启动新建图。" >&2
            exit 1
        fi
        sleep 0.1
    done
done

"$binary" 9>&- &
child=$!
forward_stop() {
    kill -TERM "$child" 2>/dev/null || true
}
trap forward_stop INT TERM HUP
# Wait for exec before unlocking so the next launcher can identify this child.
while kill -0 "$child" 2>/dev/null && ! is_mapping_process "$child"; do
    sleep 0.02
done
exec 9>&-
status=0
wait "$child" || status=$?
if kill -0 "$child" 2>/dev/null; then
    wait "$child" || status=$?
fi
exit "$status"
