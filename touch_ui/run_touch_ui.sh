#!/usr/bin/env bash
set -euo pipefail

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)

set +u
source /opt/ros/humble/setup.bash
set -u

export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export QT_X11_NO_MITSHM=1

# Auto-detect local X11 display & XAUTHORITY when launched from SSH
if [[ -z "${DISPLAY:-}" ]]; then
    gdm_xauth="/run/user/$(id -u)/gdm/Xauthority"
    if [[ -r "$gdm_xauth" ]]; then
        export XAUTHORITY="${XAUTHORITY:-$gdm_xauth}"
    fi
    detected=$(who | awk -v u="$(id -un)" '$1 == u && $2 ~ /^:[0-9]+$/ {print $2; exit}')
    if [[ -n "$detected" ]]; then
        export DISPLAY="$detected"
    elif [[ -S /tmp/.X11-unix/X1 ]]; then
        export DISPLAY=":1"
    else
        export DISPLAY=":0"
    fi
elif [[ -z "${XAUTHORITY:-}" && -r "/run/user/$(id -u)/gdm/Xauthority" ]]; then
    export XAUTHORITY="/run/user/$(id -u)/gdm/Xauthority"
fi

exec /usr/bin/python3 "$script_dir/main.py" "$@"
