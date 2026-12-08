# Visual odometry from a phone video

Estimates the camera's path from a single walking video, using only the images: no GPS, no IMU.

![demo](demo.gif)

## How it works
For every 3rd frame, compared with the previous one:
1. **Keypoints**: ORB finds up to 1000 corners per frame and describes each with a 256-bit descriptor.
2. **Matching**: brute-force matching with Hamming distance, filtered with Lowe's ratio test (0.75).
3. **Outlier removal**: RANSAC fits an essential matrix and keeps only matches consistent with one camera motion.
4. **Motion**: `recoverPose` gives the rotation `R` and translation direction `t` between the two frames.
5. **Path**: the relative motions are chained, and the camera position is drawn from above (x = left/right, z = forward).

## Run it
Tested with Python 3.12.

```bash
python -m venv .venv
.venv\Scripts\activate          # macOS/Linux: source .venv/bin/activate
pip install -r requirements.txt
```

Record your own video and save it as `walk.mp4` in this folder:
landscape, walk slowly, good light, video stabilization off if your phone allows it.

```bash
python visual_odometry.py     # video + live path, saves path_demo.mp4 (q to quit)
python explore_matching.py    # step-by-step view of matching on two frames (any key = next)
```

## Tweaking
Constants at the top of `visual_odometry.py`:
- `FOCAL_PX`: focal length in pixels. If turns look too shallow, lower it; if too sharp, raise it.
- `STEP`: frames between comparisons. Larger = more motion per step, but harder matching.
- `SCALE`, `START`: size and starting point of the drawn path on the canvas.

## Limitations
- **No real scale**: a single camera can't tell 1 cm from 1 m, so every step has length 1. The shape of the path is meaningful; its size is not.
- **Drift**: small errors add up over time, since nothing corrects the path afterwards.
- **Guessed focal length**: tuned by eye for this video instead of calibrated.

## Project files
| File | Purpose |
|------|---------|
| `visual_odometry.py` | full pipeline: reads the video, estimates motion, draws and saves the path |
| `explore_matching.py` | visual walkthrough of keypoints, ratio test and RANSAC on two frames |
| `requirements.txt` | pinned dependency versions |
| `demo.gif` | demo recording shown above |

## What I learned
- Comparing models tells you about the scene: an essential matrix kept far more inliers than a homography, so the scene has real depth.
- The focal length directly scales the estimated rotations: a wrong guess makes every turn too shallow or too sharp.

## Next steps
- calibrate the camera with a checkerboard (`cv2.calibrateCamera`) instead of guessing `FOCAL_PX`
- get real scale from a depth camera, stereo pair or IMU
- reduce drift with keyframes and loop closure (toward SLAM)