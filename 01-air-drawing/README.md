# Air drawing with hand tracking

Draw in the air with your webcam: pinch thumb and index finger to draw, release to lift the pen.

![demo](demo.gif)

## How it works
- MediaPipe detects 21 hand landmarks per frame.
- Pinch = distance thumb tip ↔ index tip, divided by hand size (wrist ↔ middle-finger base), so it works at any distance from the camera.
- Pen is down when that ratio drops below `PINCH_THRESHOLD` (0.6). A dot on your index fingertip shows the state:
  **green** = drawing, **red** = pen up.
- Each pinch starts a new stroke; strokes are drawn as connected line segments.
- The camera image is mirrored so moving your hand right draws to the right.

## Run it
You need a webcam and Python 3.12 (tested with 3.12.10; the pinned MediaPipe version doesn't support every newer Python).

```bash
python -m venv .venv
# Windows
.venv\Scripts\activate
# macOS / Linux
source .venv/bin/activate

pip install -r requirements.txt
python air_draw.py
```

| Key | Action |
|-----|--------|
| `c` | clear the drawing |
| `q` | quit |

The keys only work while the video window has focus.

## Tweaking
All settings are constants at the top of [air_draw.py](air_draw.py):

- `PINCH_THRESHOLD`: raise it if strokes don't start when you pinch, lower it if the pen goes down too easily.
- Camera: `cv2.VideoCapture(0)` uses the default webcam; try `1`, `2`, … if you have more than one.

## Troubleshooting
- **Window opens and closes right away / no image**: the camera couldn't be opened. Close other apps using it or change the camera index.
- **`AttributeError: module 'mediapipe' has no attribute 'solutions'`**: you have a newer MediaPipe. Reinstall the pinned versions with `pip install -r requirements.txt`.
- **Hand not detected**: use good, even lighting and keep the whole hand in frame.

## Project files
| File | Purpose |
|------|---------|
| `air_draw.py` | the whole app: camera loop, hand tracking, pinch detection, drawing |
| `requirements.txt` | pinned dependency versions |
| `demo.gif` | demo recording shown above |

## What I learned
- A fixed pixel threshold breaks when the hand moves closer to the camera, so the pinch distance needs to be normalised.
- MediaPipe returns landmarks normalised to 0–1 and expects RGB images; OpenCV works in pixels and BGR.
- A newer MediaPipe release removed the API this code uses, so exact versions are pinned in `requirements.txt`.

## Next steps
- track both hands, each drawing in its own colour
- separate thresholds for pen down and pen up to stop strokes breaking when the ratio flickers near the threshold
- smooth the fingertip position to get cleaner lines
- next project: estimate the camera's path from a walking video (see [02-visual-odometry](../02-visual-odometry/))
