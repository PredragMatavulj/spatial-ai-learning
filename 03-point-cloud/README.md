# Depth image → 3D point cloud

Turns one color + depth image pair from the TUM RGB-D dataset into a colored 3D point cloud.

![demo](demo.png)

## How it works
- **Depth to meters:** TUM stores depth as 16-bit integers; value / 5000 = meters. 0 means "no measurement".
- **Back-projection (pinhole model):** every pixel (u, v) with depth Z becomes a 3D point
  X = (u − cx) · Z / f,  Y = (v − cy) · Z / f.
- **Cleanup:** points farther than 4 m are dropped (noisiest), and isolated points
  ("flying pixels" at object edges) are removed with a statistical outlier filter.

## Run it
```bash
cd 03-point-cloud
python -m venv .venv
.venv\Scripts\activate          # macOS/Linux: source .venv/bin/activate
pip install -r requirements.txt
python point_cloud.py           # downloads a sample frame, shows the cloud, saves desk.ply
```
In the 3D window: drag to rotate, scroll to zoom.

## What I learned
- Depth formats differ between datasets (TUM: /5000, Redwood: /1000), so always check the documentation.
- Load 16-bit depth with `cv2.IMREAD_UNCHANGED`, otherwise it's squashed to 8 bit.
- A single view is only 2.5D: surfaces hidden behind objects are missing.
- Depth noise and quantization grow with distance, which you see as stripes on far surfaces.