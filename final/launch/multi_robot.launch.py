import os
import shutil
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

ROBOTS = {
    "tb3_0": (-2.5, 3.5, 0.0),
    "tb3_1": (1.0, 3.0, 0.0),
}
CAMERA_SIZE = (640, 360)
CAMERA_RATE = 10

TB3_SHARE = get_package_share_directory("turtlebot3_gazebo")
WAFFLE_SDF = os.path.join(TB3_SHARE, "models", "turtlebot3_waffle", "model.sdf")
WAFFLE_URDF = os.path.join(TB3_SHARE, "urdf", "turtlebot3_waffle.urdf")
FINAL_SHARE = get_package_share_directory("final")
CONFIG = os.path.join(FINAL_SHARE, "config")
RVIZ_CONFIG = os.path.join(FINAL_SHARE, "rviz", "multi_robot.rviz")
WORLD = os.path.join(
    get_package_share_directory("midterm"),
    "worlds",
    "turtlebot3_house_with_human.world",
)


def namespaced_sdf(ns: str, out_dir: str) -> str:
    root = ET.parse(WAFFLE_SDF).getroot()

    for el in root.iter("odometry_frame"):
        el.text = f"{ns}/{el.text}"
    for el in root.iter("robot_base_frame"):
        el.text = f"{ns}/{el.text}"
    for el in root.iter("frame_name"):
        el.text = f"{ns}/{el.text}"
    missing_frames = {
        "camera_driver": "camera_rgb_optical_frame",
        "turtlebot3_imu": "imu_link",
    }
    for sensor in root.iter("sensor"):
        if sensor.get("type") == "camera":
            sensor.find("update_rate").text = str(CAMERA_RATE)
            image = sensor.find("camera/image")
            image.find("width").text = str(CAMERA_SIZE[0])
            image.find("height").text = str(CAMERA_SIZE[1])
    for plugin in root.iter("plugin"):
        frame = missing_frames.get(plugin.get("name"))
        if frame is not None:
            ET.SubElement(plugin, "frame_name").text = f"{ns}/{frame}"

    path = os.path.join(out_dir, f"{ns}.sdf")
    with open(path, "w") as f:
        f.write('<?xml version="1.0" ?>\n' + ET.tostring(root, encoding="unicode"))
    return path


def robot_params(ns: str, template: str, out_dir: str) -> str:
    with open(os.path.join(CONFIG, template)) as f:
        params = yaml.safe_load(f.read().replace("ROBOT_NS", ns))
    path = os.path.join(out_dir, f"{ns}_{template.replace('_template', '')}")
    with open(path, "w") as f:
        yaml.safe_dump({ns: params}, f)
    return path


def nav2_nodes(ns: str, params: str) -> list:
    servers = {
        "nav2_controller": ("controller_server", [("cmd_vel", "cmd_vel_nav")]),
        "nav2_smoother": ("smoother_server", []),
        "nav2_planner": ("planner_server", []),
        "nav2_behaviors": ("behavior_server", []),
        "nav2_bt_navigator": ("bt_navigator", []),
        "nav2_waypoint_follower": ("waypoint_follower", []),
        "nav2_velocity_smoother": (
            "velocity_smoother",
            [("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "cmd_vel")],
        ),
    }
    nodes = [
        Node(
            package=pkg,
            executable=name,
            name=name,
            namespace=ns,
            parameters=[params],
            remappings=remaps,
            output="screen",
        )
        for pkg, (name, remaps) in servers.items()
    ]
    nodes.append(
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_navigation",
            namespace=ns,
            parameters=[
                {
                    "use_sim_time": True,
                    "autostart": True,
                    "node_names": [name for name, _ in servers.values()],
                }
            ],
            output="screen",
        )
    )
    return nodes


def robot_nodes(ns: str, teammate: str, pose: list, tmp_dir: str, urdf: str, show: bool) -> list:
    spawn = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-entity",
            ns,
            "-file",
            namespaced_sdf(ns, tmp_dir),
            "-robot_namespace",
            ns,
            "-timeout",
            "120",
            "-x",
            pose[0],
            "-y",
            pose[1],
            "-z",
            "0.01",
            "-Y",
            pose[2],
        ],
        output="screen",
    )
    slam = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        namespace=ns,
        parameters=[robot_params(ns, "slam_template.yaml", tmp_dir)],
        output="screen",
    )
    return [
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[slam])),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace=ns,
            parameters=[
                {
                    "use_sim_time": True,
                    "robot_description": urdf,
                    "frame_prefix": f"{ns}/",
                }
            ],
            output="screen",
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            namespace=ns,
            arguments=["--frame-id", "world", "--child-frame-id", f"{ns}/map"],
            output="screen",
        ),
        *nav2_nodes(ns, robot_params(ns, "nav2_template.yaml", tmp_dir)),
        Node(
            package="frontier_exploration_ros2",
            executable="frontier_explorer",
            name="frontier_explorer",
            namespace=ns,
            parameters=[robot_params(ns, "frontier_template.yaml", tmp_dir)],
            output="screen",
        ),
        Node(
            package="midterm",
            executable="human_detector",
            namespace=ns,
            parameters=[
                {
                    "use_sim_time": True,
                    "map_frame": f"{ns}/map",
                    "camera_frame": f"{ns}/camera_rgb_optical_frame",
                    "odom_frame": f"{ns}/odom",
                    "max_range": 3.0,
                    "max_rate": 2.0,
                    "confirm_frames": 2,
                    "num_threads": 2,
                    "refine": True,
                    "show": show,
                }
            ],
            output="screen",
        ),
        Node(
            package="final",
            executable="btree",
            namespace=ns,
            parameters=[{"use_sim_time": True, "teammate": teammate}],
            output="screen",
        ),
    ]


def launch_robots(context):
    tmp_dir = tempfile.mkdtemp(prefix="final_launch_")
    with open(WAFFLE_URDF) as f:
        urdf = f.read()

    actions = [
        RegisterEventHandler(
            OnShutdown(
                on_shutdown=lambda event, context: shutil.rmtree(
                    tmp_dir, ignore_errors=True
                )
            )
        )
    ]
    show = LaunchConfiguration("show_camera").perform(context).lower() == "true"
    for ns in ROBOTS:
        pose = [
            LaunchConfiguration(f"{ns}_{k}").perform(context) for k in ("x", "y", "yaw")
        ]
        teammate = next(other for other in ROBOTS if other != ns)
        actions += robot_nodes(ns, teammate, pose, tmp_dir, urdf, show)
    return actions


def generate_launch_description():
    args = [
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("show_camera", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
    ]
    for ns, pose in ROBOTS.items():
        args += [
            DeclareLaunchArgument(f"{ns}_{k}", default_value=str(v))
            for k, v in zip(("x", "y", "yaw"), pose)
        ]

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("gazebo_ros"), "launch", "gazebo.launch.py"
            )
        ),
        launch_arguments={"world": WORLD, "gui": LaunchConfiguration("gui")}.items(),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", RVIZ_CONFIG],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return LaunchDescription(
        [*args, gazebo, OpaqueFunction(function=launch_robots), rviz]
    )
