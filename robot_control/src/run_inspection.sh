#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
set -u

project=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
exec flock -n -F "$project/build/.a2_inspection.lock" \
    "$project/build/a2_waypoint_route" --inspection "$project" "$@"
