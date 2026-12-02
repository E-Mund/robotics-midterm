#!/usr/bin/env bash
# Start the two-robot house simulation workflow.
# Requires an installed ROS 2 Humble environment and built workspace packages.
# Usage: ./run.sh
# Publish goals separately. Ctrl-C stops the started processes.
set -e

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if ! command -v ros2 >/dev/null; then
    if [[ ! -f /opt/ros/humble/setup.bash ]]; then
        echo "ROS 2 Humble is unavailable. Install it and its dependencies, or source your ROS environment first." >&2
        exit 1
    fi
    source /opt/ros/humble/setup.bash
fi

# Load the built packages, as the workspace's run wrapper does.
OVERLAY="$WS/install/local_setup.bash"
if [[ ! -f "$OVERLAY" && "$(basename "$(dirname "$WS")")" == src ]]; then
    OVERLAY="$WS/../../install/local_setup.bash"
fi
if [[ -f "$OVERLAY" ]]; then
    source "$OVERLAY"
fi

export TURTLEBOT3_MODEL=waffle
pids=()

start() {
    "$@" &
    pids+=("$!")
}
cleanup() {
    if ((${#pids[@]})); then
        kill "${pids[@]}" 2>/dev/null || true
        wait || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# Gazebo publishes the camera images, so it gets the larger shared-memory
# segment (config/fastdds.xml); without it /tf reaches SLAM late.
start env FASTRTPS_DEFAULT_PROFILES_FILE="$WS/config/fastdds.xml" \
    ros2 launch gazebo_ros gazebo.launch.py \
    world:="$WS/worlds/turtlebot3_house_with_human.world"
start ros2 launch turtlebot3_gazebo robot_state_publisher.launch.py \
    use_sim_time:=true
start ros2 launch turtlebot3_gazebo spawn_turtlebot3.launch.py \
    x_pose:=-2.5 y_pose:=3.5
# Second robot under /tb2 with its own TF tree (/tb2/tf), map, Nav2 and
# explorer. Its model and configs are copies with /tb2 names substituted.
TB3="$(ros2 pkg prefix turtlebot3_gazebo)/share/turtlebot3_gazebo"
T="${TMPDIR:-/tmp}/rescue_tb2"
NS=(-r __ns:=/tb2 -r /tf:=tf -r /tf_static:=tf_static -p use_sim_time:=true)
sed 's|<!-- <namespace>/tb3</namespace> -->|<remapping>/tf:=tf</remapping>|' \
    "$TB3/models/turtlebot3_waffle/model.sdf" > "$T.sdf"
sed 's|: /|: /tb2/|' "$WS/config/nav2.yaml" > "$T.nav2.yaml"
sed 's|^slam_toolbox:|/**:|; s|: /|: /tb2/|' "$WS/config/slam.yaml" > "$T.slam.yaml"
sed 's|^frontier_explorer:|/**:|; s|: /|: /tb2/|' "$WS/config/frontier.yaml" \
    > "$T.frontier.yaml"
start ros2 run gazebo_ros spawn_entity.py -entity tb2 -file "$T.sdf" \
    -robot_namespace tb2 -x -1.5 -y 3.5 -z 0.01
start ros2 run robot_state_publisher robot_state_publisher \
    "$TB3/urdf/turtlebot3_waffle.urdf" --ros-args "${NS[@]}"
start ros2 run slam_toolbox async_slam_toolbox_node --ros-args \
    --params-file "$T.slam.yaml" -p map_name:=/tb2/map "${NS[@]}"
# navigation_launch.py does not namespace its own nodes, so wrap it.
cat > "$T.nav2.launch.py" <<'EOF'
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([GroupAction([
        PushRosNamespace("tb2"),
        IncludeLaunchDescription(PathJoinSubstitution([
            FindPackageShare("nav2_bringup"), "launch", "navigation_launch.py"])),
    ])])
EOF
start ros2 launch "$T.nav2.launch.py" namespace:=tb2 \
    use_sim_time:=true params_file:="$T.nav2.yaml"
start ros2 run frontier_exploration_ros2 frontier_explorer --ros-args \
    --params-file "$T.frontier.yaml" -p autostart:=false "${NS[@]}"
start ros2 launch slam_toolbox online_async_launch.py \
    use_sim_time:=true \
    slam_params_file:="$WS/config/slam.yaml"
start ros2 launch nav2_bringup navigation_launch.py \
    use_sim_time:=true \
    params_file:="$WS/config/nav2.yaml"
start ros2 launch frontier_exploration_ros2 frontier_explorer.launch.py \
    use_sim_time:=true autostart:=false control_service_enabled:=true \
    params_file:="$WS/config/frontier.yaml"
# Nav2's global costmaps read the merged maps, so either robot can plan
# through what the other has explored.
start ros2 run rescue map_merge
start ros2 run rescue human_detector --ros-args -p use_sim_time:=true -p show:=true \
    -p num_threads:=2
start ros2 run rescue human_detector --ros-args -p show:=true -p num_threads:=2 \
    "${NS[@]}"
start ros2 run rescue btree --ros-args -p use_sim_time:=true \
    -r other_human_location:=/tb2/human_location
# Same tree for tb2: its own explorer and detector; robot 1's detection is its goal.
start ros2 run rescue btree --ros-args -p use_sim_time:=true -r __ns:=/tb2 \
    -r /control_exploration:=control_exploration \
    -r other_human_location:=/human_location
# One RViz window per robot, using Nav2's own views (map, robot model,
# costmaps, plans). Software rendering, as in `pixi run rviz-software`.
RVIZ=(env LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb
    ros2 launch nav2_bringup rviz_launch.py)
start "${RVIZ[@]}"
start "${RVIZ[@]}" namespace:=tb2 use_namespace:=true \
    rviz_config:="$(ros2 pkg prefix nav2_bringup)/share/nav2_bringup/rviz/nav2_namespaced_view.rviz"

wait
