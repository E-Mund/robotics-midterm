#!/usr/bin/env bash
set -e

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if ! command -v ros2 >/dev/null; then
    if [[ ! -f /opt/ros/humble/setup.bash ]]; then
        echo "ROS 2 Humble is unavailable. Install it and its dependencies, or source your ROS environment first." >&2
        exit 1
    fi
    source /opt/ros/humble/setup.bash
fi

OVERLAY="$WS/install/local_setup.bash"
if [[ ! -f "$OVERLAY" && "$(basename "$(dirname "$WS")")" == src ]]; then
    OVERLAY="$WS/../../install/local_setup.bash"
fi
if [[ ! -f "$OVERLAY" ]]; then
    echo "Workspace is not built: run colcon build in $WS first." >&2
    exit 1
fi
source "$OVERLAY"

exec ros2 launch final multi_robot.launch.py "$@"
