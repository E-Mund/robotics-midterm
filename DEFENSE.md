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
21. [Behavior tree](#21-behavior-tree)
22. [Exploration strategy](#22-exploration-strategy)
23. [Victim communication](#23-victim-communication)
24. [SLAM starts after spawn](#24-slam-starts-after-spawn)
25. [Detector performance and timing](#25-detector-performance-and-timing)
26. [Detection range and refinement](#26-detection-range-and-refinement)
27. [Navigating to the victim](#27-navigating-to-the-victim)
28. [Speeds](#28-speeds)
29. [Test results](#29-test-results)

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

**What.** `tb3_0` at (-2.5, 3.5), the midterm start; `tb3_1` at (1.0, 3.0),
both facing +x. Position and heading are launch arguments
(`tb3_1_x:=… tb3_1_y:=… tb3_1_yaw:=…`, yaw in radians).

**Why.** The TurtleBot3 house default for the second robot, (-2.0, -0.5),
is outside the house in this world (checked with a top-down Gazebo render):
that robot could never get in. (1.0, 3.0) is inside, in a different room
from `tb3_0`, so the two start exploring different parts of the house.

**Questions.** *Why not spawn next to the victim?* That would skip the
search, which is the point of the task.

## 12. Odometry is reported in world coordinates

**What (observation).** Right after spawning, `tb3_0`'s lidar sits at
(-2.56, 3.50) in `tb3_0/odom`, which is its world spawn pose, not (0, 0).
SLAM then starts each map frame aligned with odom: `tb3_0` reads
(-2.50, 3.50) in `tb3_0/map`.

**Why.** The stock SDF does not set `odometry_source` on the diff drive
plugin; the default reports pose from Gazebo's world state.

**Relevance.** Directly affects the `world → tb3_X/map` transforms
(entry 20). It is simulation-specific: real wheel odometry starts at zero.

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
  the shared frame and deciding what is sent to the teammate is covered in
  entries 20 and 23.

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

**Update.** In the full mission this error was larger and systematic; see
entry 26 for the measurements and the fix.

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

## 21. Behavior tree

**What.** One py_trees_ros tree per robot (`final/final/btree.py`), ticked
every 100 ms. Rendered from the code in `docs/behavior_tree.png` (orange
boxes are Sequences, Ⓜ marks memory; the octagon is the Selector):

```
Timeout 5 min
└── Main (Sequence, memory)
    ├── Init (Sequence, memory)
    │   ├── Found_Victim := false
    │   └── Teammate_Found_Victim := false
    └── Mission (Sequence, reactive)
        ├── Sense (Sequence, reactive)
        │   ├── Check_For_Victim      writes Found_Victim, Victim_Pose
        │   ├── Listen_For_Teammate   writes Teammate_Found_Victim, Teammate_Victim_Pose
        │   └── Notify_Teammate       reads Found_Victim, Victim_Pose
        └── React (Selector, reactive)
            ├── I Found It (Sequence, memory)
            │   ├── Is_Victim_Found?
            │   └── Go_To_Victim (NavigateTo Victim_Pose)
            ├── Teammate Found It (Sequence, memory)
            │   ├── Did_Teammate_Find_Victim?
            │   └── Go_To_Teammate (NavigateTo Teammate_Victim_Pose)
            └── Search (SuccessIsRunning)
                └── Explore
```

**Why this shape.**
- *Sense then React* is the standard py_trees_ros pattern: sensing leaves
  copy the latest data into the blackboard every tick, then the decision
  part reads it. All three sensing leaves always return SUCCESS, so React is
  always reached.
- *React is a reactive Selector.* Priorities are re-checked every tick: my
  own detection beats the teammate's report, which beats searching. When a
  report arrives, the running `Explore` is preempted (its `terminate` stops
  the explorer) without any explicit "stop exploring" logic.
- *`SuccessIsRunning` on Search.* The explorer reports SUCCESS when the
  house is fully mapped; without the decorator that would end the mission
  without the victim.
- *Memory only where it is harmless.* `Init` runs once. The two "found it"
  branches have memory so the condition is not re-evaluated while driving,
  but React above them is reactive, so a higher priority branch still wins.
- *Timeout at the root* enforces the 5-minute limit; on timeout every
  running leaf is terminated (Nav2 goals are cancelled).
- *Keeps ticking after success.* A robot that reached the victim keeps
  ticking, so later, better estimates from its detector are still forwarded
  to the teammate and it re-approaches if the estimate moves. The tree stops
  only on failure.

**Alternatives.** The first design (`Turtle1.xml` v1) ran Check, Listen and
Explore in a Parallel under the Selector. Once a "found it" branch took
over, the Parallel was no longer ticked, so new estimates and teammate
messages never reached the blackboard. Moving sensing out of the Selector
fixed this.

**Questions.**
- *Why not a Parallel at the root?* A reactive Sequence gives a fixed order
  (sense, then decide) every tick, which is easier to reason about.
- *What happens if both robots see the victim?* Each takes "I Found It"
  (own detection has priority) and both still notify each other.

## 22. Exploration strategy

**What.** Each robot runs its own frontier explorer on its own SLAM map
(entry 10). `Explore` starts it through the `control_exploration` service
and stops it in `terminate`. The two robots start in different rooms
(entry 11).

**Why.** No map merging or task allocation: two independent explorers
starting apart already cover different parts of the house first, and the
first detection ends the search for both.

**Alternatives.** A shared merged map with frontier allocation between the
robots: less duplicated work, but a second package and more failure points.

**Evidence.** Across the final test runs (entry 29) the first detection came
after 58–145 s.

## 23. Victim communication

**What.** `Notify_Teammate` publishes `geometry_msgs/PointStamped` on
`/tb3_X/victim`, latched (transient local), in the shared `world` frame.
`Listen_For_Teammate` subscribes to the teammate's topic
(`/tb3_Y/victim`, set by the `teammate` parameter). A robot never listens to
its own topic, so it cannot react to its own reports.

**Why.**
- *PointStamped:* the frame travels with the point, so the receiver
  transforms it into its own map with tf2 (entry 20).
- *Latched:* a report published before the teammate's subscriber is ready
  is still delivered.
- *Re-published on change:* each refined estimate (entry 26) is sent again,
  and `NavigateTo` follows it.

**Alternatives.** A service call (needs the teammate up, and blocks), or one
shared topic for both robots (then each must filter out its own messages).

## 24. SLAM starts after spawn

**What.** Each robot's slam_toolbox is started by an `OnProcessExit`
handler on that robot's `spawn_entity`, so it starts only after the robot
exists in Gazebo.

**Why.** Started together with everything else, slam_toolbox hung at startup
in about 4 of 5 runs (it printed "Node using stack size" and never "Using
solver plugin"); that robot never got a map. Gazebo's clock and the robot's
TF are not ready yet at that point.

**Evidence.** In every run since (17 headless runs plus GUI runs), both
SLAM nodes started.

## 25. Detector performance and timing

**What.**
- The camera is rewritten in the generated SDF to 640×360 at 10 Hz (the
  stock model is 1920×1080 at 30 Hz).
- The detector processes at most 2 images/s (`max_rate`) with 2 OpenCV
  threads (`num_threads`).
- TF is received on a separate node and thread, and the camera pose is
  looked up at the image's timestamp (`lookup_transform_full` through odom).

**Why.**
- Two detectors used about 375% CPU each and starved Nav2 and SLAM. YOLOX
  resizes every image to 640 wide anyway, so the larger image only cost
  rendering and copying. Total CPU dropped from about 78% to 21%.
- With TF on the same thread as YOLOX, the TF buffer fell tens of seconds
  behind and one detection was placed at (9.17, 8.94), outside the house.
  Using the pose at the image time means the robot's motion during inference
  does not move the estimate.

## 26. Detection range and refinement

**What.** Detections farther than 3 m are ignored (`max_range`), 2
consecutive frames confirm a detection (`confirm_frames`), and with
`refine: true` the detector publishes a new estimate whenever it sees the
person from at least 0.25 m closer than its best view so far.

**Why (measured).** The position is found by projecting the bottom of the
bounding box onto the floor. The camera is only about 12 cm high, so a few
pixels of error at the feet are tens of centimetres on the floor. A robot
spawned at known positions north of the victim (6.1, -4.4) measured:

| True distance | Estimate | Error |
|---|---|---|
| 2.0 m | (6.14, -3.95) | 0.45 m too close |
| 2.8 m | (6.14, -5.02) | 0.62 m too far |

The error is along the line of sight and changes sign with distance. Since
the victim's room is only visible through its north doorway, every first
detection came from about the same place and was about 0.8 m too far south,
often behind the room's wall, where the teammate could not reach it.
Refinement makes the estimate converge as the finder approaches (for
example 2.9 m → 2.2 m → 1.2 m: error 0.97 → 0.42 → 0.45 m), and the
teammate is sent each new estimate.

**Alternatives tried.**
- *Distance from box height:* does not work here. The camera sees 35°
  vertically from 12 cm off the floor, so the person's head is out of frame
  closer than about 5 m and the box height is not the person's height.
- *Lidar range:* Gazebo actors have no collision, so the lidar does not see
  the person.
- *Shorter range alone (2.5 m):* more accurate, but a robot passing the
  doorway was not in range long enough and one run found nothing.

## 27. Navigating to the victim

**What.** `NavigateTo` (used by both "found it" branches):
- re-reads the goal from the blackboard every tick and transforms it into
  the robot's own map;
- succeeds when the robot's TF position is within 1.0 m of the goal;
- re-sends the Nav2 goal when the target moves more than 0.3 m, and retries
  1 s after a finished or rejected goal;
- cancels its goal in `terminate`.

Nav2's global costmap is a 30 × 30 m rolling window and the planner allows
unknown space with a 1.0 m goal tolerance.

**Why.**
- *Success from TF distance, not Nav2's result:* a goal preempted just as it
  finished could report SUCCEEDED for the old goal; the measured distance
  can't be wrong that way.
- *Rolling costmap:* the teammate usually has not mapped the victim's room.
  With the costmap the size of its own map, the goal had to be clamped to
  the map's edge, which was often a wall, and the robot parked on the wrong
  side of it. With a larger costmap it plans through unknown space and
  replans as the lidar reveals walls.
- *1.0 m planner tolerance:* goals next to walls are inside the inflation;
  with 0.15 m the planner failed and Nav2 looped through recovery behaviours.
- *1.0 m stopping radius:* with estimates within about 0.5 m of the true
  position, 1.0 m keeps the robot within the 2 m success distance.

## 28. Speeds

**What.** Nav2 cruise speed 0.5 → 0.7 m/s and turning 1.0 → 1.8 rad/s
(controller, behaviours and velocity smoother); the frontier explorer's
speed parameters match. Explorer goal preemption is on.

**Why.** Exploration time is mostly driving and turning towards frontiers.
The velocity smoother has its own limits, so it must be raised too. The
explorer uses its speed parameters only to estimate travel time when
choosing frontiers.

**Questions.** *Is 0.7 m/s realistic?* No: a real Waffle tops out at about
0.26 m/s. This is a simulation-only setting.

## 29. Test results

Headless full missions with the final configuration (runs 15–17), plus a
watched GUI run:

| Run | Finder | Teammate | Result |
|---|---|---|---|
| 15 | tb3_1, 71 s | tb3_0, 121 s | complete |
| 16 | tb3_1, 78 s | tb3_0, 103 s | complete |
| 17 | tb3_1, 63 s | tb3_0 1.13 m from estimate at timeout | BT failed; physically 1.25 m from the victim |
| GUI | | | complete |
