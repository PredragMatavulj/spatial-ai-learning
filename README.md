# Spatial AI Learning Path

Small, self-contained computer-vision projects working toward spatial AI for robotics: camera-based perception, 3D mapping, scene understanding, and robot grasping. Each folder runs on its own.

## Projects

| # | Project | What it does | Demo |
|---|---------|--------------|------|
| 01 | [Air drawing](01-air-drawing/) | Hand tracking with MediaPipe; pinch to draw in the air | <img src="01-air-drawing/demo.gif" width="260"> |
| 02 | [Visual odometry](02-visual-odometry/) | Estimates the camera's path from a phone video (ORB, RANSAC, essential matrix) | <img src="02-visual-odometry/demo.gif" width="260"> |

## Roadmap

- [x] **01 Hand tracking**: landmarks, gestures, real-time interaction
- [x] **02 Visual odometry**: camera motion from a single video
- [ ] **03 Depth → 3D point cloud**: RGB-D images to 3D with Open3D
- [ ] **04 3D room map**: fusing frames into one map (ICP, occupancy / SDF)
- [ ] **05 Language in 3D**: CLIP / DINOv2 features on 3D points, queried with text
- [ ] **06 Scene graph & grasping**: objects and relations; simulated robot arm (PyBullet / MuJoCo)

## Running a project

Each project has its own `README.md` and `requirements.txt`, because dependencies
differ between projects. Use a separate virtual environment per project:

```bash
cd 01-air-drawing
python -m venv .venv
.venv\Scripts\activate        # Windows  (macOS/Linux: source .venv/bin/activate)
pip install -r requirements.txt
```