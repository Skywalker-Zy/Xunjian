#!/usr/bin/env bash
set -euo pipefail

# Stop any running touch_ui and relaunch it cleanly on the local 7-inch display in the background.

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
mkdir -p "$script_dir/data"

"$script_dir/stop_touch_ui.sh"
sleep 0.4

nohup "$script_dir/run_touch_ui.sh" "$@" >> "$script_dir/data/autostart.log" 2>&1 < /dev/null &
new_pid=$!
echo "touch_ui 已在后台重启 (PID: $new_pid)，日志：$script_dir/data/autostart.log"
