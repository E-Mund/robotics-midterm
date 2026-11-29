# Final Project: Two-Robot Victim Search

## Setup

Requires Ubuntu 22.04 (native or VM). Pick one install path.

**Check your architecture first:** `uname -m`
- `x86_64` (Intel Mac VM, regular PC): either path works.
- `aarch64` (Apple Silicon Mac VM): **use pixi**. apt has no Gazebo Classic for arm64.

### Option A: pixi (any architecture)
```bash
curl -fsSL https://pixi.sh/install.sh | bash   # then open a new terminal
pixi run setup    # installs ROS 2 Humble + Gazebo into .pixi/, clones the explorer, builds
pixi run start    # same as ./run.sh
```

### Option B: apt (x86_64 only)
Install ROS 2 Humble Desktop: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html
```bash
./setup.sh        # clones the explorer, installs apt deps with rosdep, builds
./run.sh
```

### Launch arguments
`./run.sh gui:=false rviz:=false show_camera:=true tb3_0_x:=... tb3_0_y:=... tb3_0_yaw:=...`

### Running in a VM
- Give the VM at least 4 cores and 8 GB RAM, and enable 3D acceleration.
- If Gazebo or RViz crash or show a black window: `export LIBGL_ALWAYS_SOFTWARE=1` before running.
- If the sim is slow, run with `gui:=false` (RViz still shows everything).

---

# Midterm Programming Assignment
## Running instructions

From the top-level folder, run `./run.sh`.

Requires ROS 2 Humble with Gazebo Classic, `gazebo_ros`, `turtlebot3_gazebo`, `slam_toolbox`, `nav2_bringup`, `frontier_exploration_ros2`, `cv_bridge`, OpenCV and NumPy.
Runtime settings use `midterm/config/*_coverage.yaml`.

## Navigation - Roberto Molina
Runs frontier navigation to explore the environment and implements custom goal logic. Send goals in another terminal:

```bash
ros2 topic pub --once /goal1 geometry_msgs/msg/PointStamped \
  '{header: {frame_id: map}, point: {x: -3.8, y: 3.5, z: 0.0}}'
ros2 topic pub --once /goal2 geometry_msgs/msg/PointStamped \
  '{header: {frame_id: map}, point: {x: -6.3, y: 3.0, z: 0.0}}'
ros2 topic pub --once /goal3 geometry_msgs/msg/PointStamped \
  '{header: {frame_id: map}, point: {x: -2.5, y: 3.5, z: 0.0}}'
```

## Human detection - Ethan Mund

`human_detector` subscribes to the camera and runs YOLOX with OpenCV.

## Goal logic - Nathanael Hazard
Worked out goal logics in tandem with Roberto to accept the goals and start movements.

Sources:

- Frontier navigation: [frontier_exploration_ros2](https://github.com/mertgulerx/frontier_exploration_ros2)
- Model: [OpenCV Zoo YOLOX](https://huggingface.co/opencv/opencv_zoo/tree/main/models/object_detection_yolox) (`object_detection_yolox_2022nov.onnx`, Apache-2.0)
- Pre/post-processing based on the OpenCV Zoo demo: [`yolox.py`](https://huggingface.co/opencv/opencv_zoo/blob/main/models/object_detection_yolox/yolox.py) (anchor grid decoding, NMS) and [`demo.py`](https://huggingface.co/opencv/opencv_zoo/blob/main/models/object_detection_yolox/demo.py) (letterbox / unletterbox)
