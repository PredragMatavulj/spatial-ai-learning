# ROS 2 visual odometry

The visual odometry from [02-visual-odometry](../02-visual-odometry/) as a ROS 2 system:
a video node publishes camera images, a VO node estimates the camera motion,
and RViz shows the path and the moving camera frame live.

![demo](demo.gif)

## How it works

```
video_publisher ──/camera/image_raw──► vo_node ──/vo/path──────────► RViz
 (reads walk.mp4,    sensor_msgs/Image   (ORB + RANSAC     nav_msgs/Path
  every 3rd frame)                         + recoverPose)  ─TF odom → camera_optical─►
```

- **`video_publisher`** reads a video and publishes every `skip_frames + 1`-th frame at 10 Hz.
- **`vo_node`** subscribes to the images. For each new image, it estimates the motion from the previous one
  (`estimate_motion` from project 02), chains the motions, and publishes:
  - the full trajectory as a `nav_msgs/Path` on `/vo/path`
  - the current camera pose as a TF transform `odom → camera_optical`
- **Axes:** OpenCV cameras use x right, y down, z forward; ROS uses x forward, y left, z up.
  One fixed matrix (`CAM_TO_ROS`) converts positions and rotations; orientations are sent as quaternions.
- **`vo.launch.py`** starts both nodes and RViz with a saved configuration.

## Run it
Tested on Ubuntu 24.04 (in WSL2 on Windows 11) with ROS 2 Jazzy.

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-cv-bridge python3-opencv python3-scipy

# put the package into a ROS workspace (a symbolic link keeps it in sync with this repo)
mkdir -p ~/ros2_ws/src
ln -s /path/to/spatial-ai-learning/05-ros2-visual-odometry ~/ros2_ws/src/vo_ros

cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch vo_ros vo.launch.py
```

You need your own walking video (landscape, steady, stabilization off); set its full path in `launch/vo.launch.py`.

## Parameters
| Node | Parameter | Default | Meaning |
|------|-----------|---------|---------|
| `vo_node` | `focal_px` | 1000.0 | Focal length in pixels (tuned by eye; calibrate for real values) |
| `video_publisher` | `video_path` | – | Full path to the video |
| `video_publisher` | `skip_frames` | 2 | Frames skipped between published images |

Override them in the launch file, or when running a single node:
`ros2 run vo_ros vo_node --ros-args -p focal_px:=800.0`

## Useful commands
```bash
ros2 topic list                 # /camera/image_raw, /vo/path, /tf, ...
ros2 topic hz /vo/path          # ~10 Hz while the video runs
ros2 node info /vo_node         # what the node subscribes to and publishes
ros2 param get /vo_node focal_px
```

## Limitations
- Same as project 02: no real scale (single camera), drift accumulates, guessed focal length.
- The first frames can be lost if the publisher starts before the subscriber is connected.

## What I learned
- `rclpy.spin` is the event loop: subscriber callbacks run when a message arrives, timers when they fire.
- Path vs TF: a Path is the history, TF answers "where is the camera right now" and is what other ROS components use.
