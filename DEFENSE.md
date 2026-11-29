# Defense Notes

Arguments for each design decision, for the oral presentation. Each entry:
**What** was done, **Why**, **Alternatives** considered, **Evidence** that it
works, and **Questions** to expect.

## Contents

1. [Package layout](#1-package-layout)
2. [Robot namespaces](#2-robot-namespaces)
3. [Prefixed TF frames in the robot model](#3-prefixed-tf-frames-in-the-robot-model)
4. [robot_state_publisher frame prefix](#4-robot_state_publisher-frame-prefix)
5. [One global TF tree](#5-one-global-tf-tree)
6. [Nav2 started without navigation_launch.py](#6-nav2-started-without-navigation_launchpy)
7. [Per-robot parameter templates](#7-per-robot-parameter-templates)
8. [slam_toolbox map_name](#8-slam_toolbox-map_name)
9. [Costmap static layer map_topic](#9-costmap-static-layer-map_topic)
10. [Frontier explorer per robot](#10-frontier-explorer-per-robot)
11. [Spawn poses](#11-spawn-poses)
12. [Odometry is reported in world coordinates](#12-odometry-is-reported-in-world-coordinates)
13. [Generated files cleanup](#13-generated-files-cleanup)
14. [Inherited midterm tuning](#14-inherited-midterm-tuning)
15. [One detector per robot](#15-one-detector-per-robot)
16. [Detection accuracy](#16-detection-accuracy)
17. [RViz view](#17-rviz-view)
18. [run.sh](#18-runsh)
19. [Portability and setup](#19-portability-and-setup)
20. [TF / shared frame](#20-tf--shared-frame)
21. [Open: Behavior tree](#21-open-behavior-tree)
22. [Open: Exploration strategy](#22-open-exploration-strategy)
23. [Open: Victim communication](#23-open-victim-communication)

---

## 1. Package layout

**What.** A new `final` package holds the launch file, per-robot config
templates and (later) the BT node. It reuses the world file, detector and
YOLOX model from `midterm` through `get_package_share_directory("midterm")`.

**Why.** The assignment says to build on the midterm. Reusing instead of
copying keeps one source of truth for the world and detector; the midterm
package still runs on its own.

**Alternatives.** Putting everything in `midterm` would mix single-robot and
multi-robot code in one package named after the wrong deliverable.

**Questions.**
- *Why does `final` depend on `midterm`?* World, detector and model live there.

## 2. Robot namespaces

**What.** Each robot runs in its own namespace, `tb3_0` and `tb3_1`.
Topics, services and actions resolve under it: `/tb3_0/scan`,
`/tb3_0/map`, `/tb3_0/navigate_to_pose`, `/tb3_0/control_exploration`.

**Why.** Two robots running identical software would otherwise publish to
the same names (`/scan`, `/cmd_vel`, `/map`) and corrupt each other's data,
or both obey the same velocity command.

**How.** Gazebo plugins are spawned with `-robot_namespace tb3_X`; every ROS
node is started with `namespace=tb3_X`. The stock plugins already use
relative topic names (`scan`, `odom`, `cmd_vel`), so the namespace applies
to them without edits.

**Evidence.** `ros2 topic list` shows two complete sets of topics, one per
namespace.

**Questions.**
- *Difference between a relative and an absolute topic name?* Relative names
  (`scan`) get the node's namespace prepended; absolute names (`/scan`)
  ignore it. Every absolute name in the midterm configs had to be changed.

## 3. Prefixed TF frames in the robot model

**What.** At launch, the stock waffle SDF is copied per robot and every TF
frame name is prefixed: `odom` → `tb3_0/odom`, `base_footprint` →
`tb3_0/base_footprint`, lidar `base_scan` → `tb3_0/base_scan`. The camera
and IMU plugins had no frame name at all, so one is added:
`tb3_0/camera_rgb_optical_frame` and `tb3_0/imu_link`.
(`namespaced_sdf()` in `final/launch/multi_robot.launch.py`.)

**Why.** Namespaces apply to topic names, **not** to frame names inside
messages. Without prefixes both robots would publish `odom → base_footprint`
into `/tf`, and TF would jump between the two robots' poses. Without an
explicit camera frame, images would be stamped with the bare link name,
which no longer exists in the TF tree once the URDF frames are prefixed.

**Alternatives.**
- Per-robot TF topics (`/tb3_0/tf`) with unprefixed frames: see entry 5.
- A hand-edited SDF per robot: same result, but duplicated and easy to get
  out of sync. Generating it is what the stock `multi_robot.launch.py` in
  `turtlebot3_gazebo` does too.

**Evidence.** `/tb3_1/scan` is stamped `tb3_1/base_scan`, images
`tb3_0/camera_rgb_optical_frame`, IMU `tb3_1/imu_link`; `tf2_echo` resolves
`tb3_X/odom → tb3_X/camera_rgb_optical_frame` and `→ tb3_X/base_scan` for
both robots.

**Questions.**
- *Why did the stock multi-robot launch file not just work?* It is
  hardcoded to 4 robots in a different world, writes into the installed
  package directory, and sets every `frame_name` to `base_scan`, which is
  wrong for the camera.
- *Why does the wheel TF not need a prefix?* `publish_wheel_tf` is false in
  the stock model; wheel joints go through `robot_state_publisher` instead.

## 4. robot_state_publisher frame prefix

**What.** One `robot_state_publisher` per robot, with
`frame_prefix: tb3_X/`.

**Why.** It publishes the fixed link transforms from the URDF
(`base_footprint → base_link → base_scan`, camera links, …). The prefix
makes its frames match the ones the Gazebo plugins now use, so each robot's
chain is connected: `tb3_X/odom → tb3_X/base_footprint → … → tb3_X/camera_rgb_optical_frame`.

**Questions.**
- *What breaks if the prefix is missing?* Gazebo publishes
  `tb3_0/odom → tb3_0/base_footprint`, but the links hang off an unprefixed
  `base_footprint`, so the camera and lidar are disconnected from odom.

## 5. One global TF tree

**What.** Both robots publish into the same `/tf` topic; frames stay
separate through their prefixes.

**Why.** The assignment asks to coordinate TF within the same map frame. A
single tree lets one static transform per robot (`world → tb3_X/map`) link
both robots, so any node can transform a point from one robot's map to the
other's with a normal TF lookup.

**Alternatives.** Nav2's own multi-robot convention gives each robot a
private `/tb3_X/tf`. Then no single tree contains both robots, and relating
them needs a relay node or manual math.

**Questions.**
- *How do you know the frames do not collide?* Every frame name carries the
  robot prefix; see entry 3 evidence.

## 6. Nav2 started without navigation_launch.py

**What.** The launch file starts the same seven Nav2 servers and lifecycle
manager as `nav2_bringup/navigation_launch.py`, with the same `cmd_vel`
remappings, but not its `/tf → tf` and `/tf_static → tf_static` remaps.
(`nav2_nodes()`.)

**Why.** Under a namespace those remaps make Nav2 listen on `/tb3_X/tf`,
the per-robot convention rejected in entry 5. Nav2 would see no transforms
at all, because everything is published on the global `/tf`.

**Alternatives.** Including `navigation_launch.py` and trying to override
its remaps from outside; fragile and hard to explain.

**Evidence.** `ros2 lifecycle get` reports `active` for controller,
planner, bt_navigator and velocity_smoother on both robots; both robots
navigated to frontiers.

**Questions.**
- *What are the `cmd_vel` remaps for?* The controller publishes
  `cmd_vel_nav`; the velocity smoother reads it and publishes the smoothed
  command to `cmd_vel`, which the robot's diff drive plugin follows.
- *What does the lifecycle manager do?* Configures and activates the Nav2
  servers in order (`autostart: true`).

## 7. Per-robot parameter templates

**What.** `final/config/{slam,nav2,frontier}_template.yaml` are the midterm
configs with a `ROBOT_NS` placeholder. At launch, `robot_params()`:
1. replaces `ROBOT_NS` with `tb3_0` / `tb3_1`;
2. nests the whole file under a `tb3_X:` key.

Changes from the midterm configs, and nothing else:
- frames: `map`, `odom`, `base_link`, `base_footprint` → `ROBOT_NS/<frame>`
- absolute topics: `/scan`, `/odom`, `/map`, `/global_costmap/costmap` →
  `/ROBOT_NS/<topic>`
- explorer marker topics `/explore/...` → relative `explore/...`
- added `map_name` (entry 8) and costmap `map_topic` (entry 9)

Verify with `diff midterm/config/nav2_coverage.yaml final/config/nav2_template.yaml`.

**Why.** One template per component instead of two near-identical files per
robot. Step 2 (nesting) is required because a parameter file matches nodes
by fully qualified name: a top-level `controller_server:` only applies to
`/controller_server`, not `/tb3_0/controller_server`. Nav2's
`RewrittenYaml(root_key=namespace)` does the same nesting.

**Alternatives.** `RewrittenYaml` with `param_rewrites`: rewrites by key
name, but `global_frame` must be `map` in one place and `odom` in another,
so key-based rewriting cannot express it.

**Questions.**
- *Why are the explorer markers relative but costmap topics absolute?*
  Markers are published by the explorer node itself, so relative resolves to
  `/tb3_X/explore/...`. Costmap observation topics are resolved inside the
  costmap's own sub-namespace (`/tb3_X/global_costmap/`), so a relative
  `scan` would point at the wrong topic; absolute is unambiguous.

## 8. slam_toolbox map_name

**What.** `map_name: /ROBOT_NS/map` in the SLAM template.

**Why.** slam_toolbox publishes its map on the parameter `map_name`, whose
default is the absolute `/map`, so it ignores the namespace. With two robots
both maps went to the same `/map` topic. The midterm never needed it with a
single robot.

**Evidence.** Before the fix: costmaps logged *"Can't update static costmap
layer, no map received"* and the robots did not move after exploration
started. After: each robot has its own `/tb3_X/map`, and both explored.

**Questions.**
- *How did you find it?* The explorer and costmaps listened on `/tb3_X/map`,
  which stayed empty while SLAM TF was working; the library's parameter list
  showed `map_name` defaulting to `/map`.

## 9. Costmap static layer map_topic

**What.** `map_topic: /ROBOT_NS/map` on both costmaps' static layer.

**Why.** Makes each robot's costmaps read its own SLAM map explicitly
instead of relying on a default name and how it resolves inside the costmap
sub-namespace.

## 10. Frontier explorer per robot

**What.** One `frontier_explorer` per namespace, idle at startup
(`autostart: false`, `control_service_enabled: true`), controlled through
`/tb3_X/control_exploration`.

**Why.** The behavior tree decides when each robot explores and when it
stops to go to the victim, so exploration must not start on its own. The
package supports namespaces directly (relative service and action names).

**Evidence.** Both start requests returned `accepted=True, state=1`
(running), and both robots moved toward frontiers.

## 11. Spawn poses

**What.** `tb3_0` at (-2.5, 3.5), the midterm start; `tb3_1` at
(-2.0, -0.5), the TurtleBot3 house default, both facing +x. Position and
heading are launch arguments (`tb3_1_x:=… tb3_1_y:=… tb3_1_yaw:=…`, yaw in
radians).

**Why.** Known-valid free positions as a starting point. **To be revisited
as part of the exploration strategy (entry 21).**

## 12. Odometry is reported in world coordinates

**What (observation).** Right after spawning, `tb3_0`'s lidar sits at
(-2.56, 3.50) in `tb3_0/odom`, which is its world spawn pose, not (0, 0).
SLAM then starts each map frame aligned with odom: `tb3_0` reads
(-2.50, 3.50) in `tb3_0/map`.

**Why.** The stock SDF does not set `odometry_source` on the diff drive
plugin; the default reports pose from Gazebo's world state.

**Relevance.** Directly affects the `world → tb3_X/map` transforms
(entry 19). It is simulation-specific: real wheel odometry starts at zero.

## 13. Generated files cleanup

**What.** The per-robot SDFs and parameter files are written to a fresh
temporary directory and deleted on launch shutdown (`OnShutdown` handler).

**Why.** Nothing generated is left in `/tmp` or in installed package
directories between runs.

**Evidence.** The directory exists while running and is gone after Ctrl-C.

## 14. Inherited midterm tuning

Tuning carried over unchanged from the midterm configs (their original
notes, now kept here instead of in the templates):

- **SLAM:** coverage scan matching retained; the map is published every
  0.5 simulation seconds. Loop closing stays off (`do_loop_closing: false`),
  the coverage profile's workaround for observed map distortion.
- **Nav2:** validated stock-model coverage: Regulated Pure Pursuit,
  0.5 m/s, 0.2 m position tolerance. World, robot model, sensor rates and
  physics clock unchanged.
- **Frontier explorer:** greedy MRTSP ordering; start cost is translation +
  rotation time, with the gain exponent and the separate distance-return
  term set to zero.

## 15. One detector per robot

**What.** The midterm `human_detector` runs once per namespace. Two new
parameters replace its hardcoded frame names: `map_frame` (default `map`)
and `camera_frame` (default `camera_rgb_optical_frame`); the launch file
sets them to `tb3_X/map` and `tb3_X/camera_rgb_optical_frame`. The `show`
window is titled with the node's namespace. Each detector publishes
`/tb3_X/human_location` (latched `Point`) in **its own robot's map frame**.

**Why.** Each robot must detect independently; the frame names had to
follow the prefixes from entry 3. Defaults keep the midterm working
unchanged. With one shared window title, two detectors would draw into the
same window.

**Alternatives.** Reading the camera frame from the image header: works now
that images are stamped correctly, but the midterm's stock model stamps the
non-optical `camera_rgb_frame`, so an explicit parameter is safer.

**Evidence.** With both detectors running, the simulation kept a real-time
factor of 0.9–1.0 (sim seconds per wall second, measured from `/clock`).

**Questions.**
- *Why is the output still in the robot's own map frame?* Converting it into
  the shared frame and deciding what is sent to the teammate is part of
  entries 19 and 22.

## 16. Detection accuracy

**What (measured).** `tb3_1` spawned at (6.1, -2.4) facing south reported
the human at (6.09, -3.84) in `tb3_1/map`; ground truth from the world file
is (6.1, -4.4): 0.56 m error.

**Why the error.** The detector projects the **bottom** of the bounding box
onto the floor plane. From 2 m away the human's feet are near the bottom
edge of the image, so small pixel errors become large distance errors along
the viewing direction. Well inside the 2 m success threshold.

**Also relevant.** The human is a Gazebo **actor**: it has no collision, so
lidar, SLAM and costmaps never see it. Only the cameras do, and Nav2 can
plan a goal right on top of it.

**Questions.**
- *What if the error were larger than 2 m?* The robot would stop too far
  away. The approach goal could be refined by re-detecting on the way in.

## 17. RViz view

**What.** `final/rviz/multi_robot.rviz`, started by the launch file
(`rviz:=false` to skip). One display group per robot: map, robot model,
laser scan, Nav2 plan, frontier markers, person marker. `tb3_0` is blue,
`tb3_1` orange. Fixed frame is `world`.

**Why.** One view of both robots, for debugging and the demo video.

**Note.** Showing both robots in one view requires the shared `world` frame
(entry 19). Until it exists, set the Fixed Frame to `tb3_0/map` in RViz.

## 18. run.sh

**What.** `run.sh` sources ROS and the workspace, then runs
`ros2 launch final multi_robot.launch.py`, passing any arguments through
(`./run.sh gui:=false tb3_1_x:=1.0`). The midterm script is kept as
`run_midterm.sh`.

**Why.** One command to run the submission; the eight separate processes of
the midterm script are now all inside one launch file.

**Note.** On a cold start the full stack takes about 30–45 s until both
robots' Nav2 servers are active.

---

## 19. Portability and setup

**What.** `setup.sh` clones `frontier_exploration_ros2` at a pinned commit,
installs dependencies with rosdep (apt) and builds. A repo-local `pixi.toml`
and `pixi.lock` provide the same environment for `linux-64` and
`linux-aarch64`. `spawn_entity` waits up to 120 s for Gazebo instead of the
default 30 s.

**Why.** `deps/` is gitignored, so a fresh clone has no explorer. Every
dependency is declared in the `package.xml` files, so rosdep installs it.
Apple Silicon Macs run arm64 Ubuntu VMs, and apt has no Gazebo Classic for
arm64, but RoboStack does. With pixi, CMake does not find the environment's
Python on its own, so `setup.sh` passes `-DPython_EXECUTABLE`. A cold Gazebo
start in a container took more than 30 s and both spawns failed.

**Alternatives.** Commit the explorer source (larger repo, harder to update),
a git submodule (an extra step people forget), or a Docker image (GPU and
display passthrough is painful on a Mac VM).

**Evidence.** Each path was tested on a fresh copy of the repo with the
headless smoke test: both robots' Nav2 active, victim detected, 0 errors.
- pixi on x86_64: detection at (6.12, -4.49).
- apt in a clean `ros:humble-ros-base-jammy` container: OpenCV 4.5.4 loads
  the YOLOX model. Under Xvfb with software rendering, detection at
  (6.13, -3.65), with the camera at only about 1.6 Hz.
- arm64: the lock resolves Gazebo 11, gazebo_ros, turtlebot3_gazebo, OpenCV
  and py_trees_ros, but it has not been run.

**Questions.** "Why does it need a display to detect?" Gazebo cameras render
with OpenGL; with no display they publish nothing.

---

## 20. TF / shared frame

**What.** One `static_transform_publisher` per robot publishes an identity
`world → tb3_X/map`.

**Why.** Gazebo odom is world-referenced (entry 12), so each map already
coincides with the world. The transform connects the two TF trees so tf2 can
convert the victim point between robots, and gives RViz one fixed frame.

**Alternatives.** Copy coordinates directly (works, but hides the assumption).
Use the spawn pose as the offset (wrong here: counts the offset twice). Map
merging (needed only if the alignment were unknown).

**Evidence.** `world → tb3_0/map` and `tb3_0/map → tb3_1/map` are (0, 0, 0);
`world → tb3_X/base_footprint` equals each spawn pose.

---

## 21. Open: Behavior tree

*To be written: tree structure, node types (reactive vs memory), blackboard
keys, preemption, timeout, BT pictures for both robots.*

## 22. Open: Exploration strategy

*To be written: how the two robots divide the house, spawn poses, and the
measured time to find and confirm the victim.*

## 23. Open: Victim communication

*To be written: message definition, topic, who publishes and who listens,
and how a robot ignores its own reports.*
