#!/usr/bin/env bash
set -euo pipefail

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
mkdir -p "$script_dir/data"

# Wait briefly for GNOME desktop and USB/CAN peripherals to settle on cold boot
sleep 3
exec "$script_dir/run_touch_ui.sh" >> "$script_dir/data/autostart.log" 2>&1
