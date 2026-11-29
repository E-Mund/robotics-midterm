#!/usr/bin/env bash
set -e

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
EXPLORER_URL="https://github.com/mertgulerx/frontier_exploration_ros2.git"
EXPLORER_COMMIT="0d611801cfe152dbd5000cf0b1936783b8977bde"
EXPLORER_DIR="$WS/deps/src/frontier_exploration_ros2"

if ! command -v ros2 >/dev/null; then
    if [[ ! -f /opt/ros/humble/setup.bash ]]; then
        echo "ROS 2 Humble is unavailable. Install ros-humble-desktop first: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html" >&2
        exit 1
    fi
    source /opt/ros/humble/setup.bash
fi

if [[ ! -d "$EXPLORER_DIR/.git" ]]; then
    git clone "$EXPLORER_URL" "$EXPLORER_DIR"
fi
git -C "$EXPLORER_DIR" fetch --quiet origin
git -C "$EXPLORER_DIR" checkout --quiet "$EXPLORER_COMMIT"

EXTRA_ARGS=()
if [[ -n "${PIXI_PROJECT_ROOT:-}" ]]; then
    SKIP_ROSDEP=1
    EXTRA_ARGS=(--cmake-args "-DPython_EXECUTABLE=$CONDA_PREFIX/bin/python3" -DBUILD_TESTING=OFF)
fi

if [[ "${SKIP_ROSDEP:-0}" != 1 ]]; then
    if ! command -v rosdep >/dev/null; then
        sudo apt-get update
        sudo apt-get install -y python3-rosdep
    fi
    if [[ ! -d /etc/ros/rosdep/sources.list.d ]]; then
        sudo rosdep init
    fi
    rosdep update --rosdistro humble
    rosdep install --from-paths "$WS" --ignore-src --rosdistro humble -y
fi

cd "$WS"
colcon build "${EXTRA_ARGS[@]}" "$@"
