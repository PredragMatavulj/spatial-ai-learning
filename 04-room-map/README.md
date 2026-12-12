# 3D room map: ICP alignment + TSDF fusion

Aligns five RGB-D frames of a room (Redwood sample) and fuses them into one 3D mesh.

| Colored mesh | Geometry only |
|---|---|
| ![](demo.png) | ![](demo_geometry.png) |

## How it works
1. **Point clouds:** each frame is back-projected to 3D with the pinhole model
   (depth / 1000 = meters for Redwood; see [03-point-cloud](../03-point-cloud/)).
2. **ICP alignment:** each frame is aligned to the previous one with point-to-point ICP
   on clouds downsampled to 2 cm.
3. **Chaining:** the frame-to-frame transforms are multiplied into one transform per frame,
   so every frame lands in the coordinates of frame 0.
4. **TSDF fusion:** space is split into voxels; each stores its averaged signed distance
   to the nearest surface (+ in front, − behind). Marching cubes extracts the surface
   where the sign flips, giving a triangle mesh.

Typical ICP result between neighbouring frames: fitness ≈ 0.999, RMSE ≈ 1 cm.

## Run it
```bash
cd 04-room-map
python -m venv .venv
.venv\Scripts\activate          # macOS/Linux: source .venv/bin/activate
pip install -r requirements.txt

python room_map.py              # merged point cloud, then the mesh; saves room_mesh.ply
python explore_icp.py           # two frames before and after ICP
```
The sample data is downloaded automatically by Open3D on the first run.
In the 3D windows: drag to rotate, scroll to zoom.

## Project files
| File | Purpose |
|------|---------|
| `room_map.py` | full pipeline: point clouds, ICP chaining, TSDF fusion, mesh |
| `explore_icp.py` | two frames before and after ICP alignment (red = target, blue = source) |
| `requirements.txt` | pinned dependency versions |
| `demo.png`, `demo_geometry.png` | screenshots shown above |

## Settings worth trying
- `FRAME_B` in `explore_icp.py`: frames far apart (e.g. 0 and 4) align only roughly, because ICP needs a good starting guess.
- `TSDF_RESOLUTION`: finer voxels give more detail on close objects but don't fix noisy far walls.
- `TSDF_TRUNC`: width of the band around each surface that each frame updates.
- `SHOW_GEOMETRY_ONLY`: switch to the grey mesh

## Limitations
- Only five frames: far walls stay bumpy, and areas hidden behind objects stay empty
  (see the chair-shaped hole in the wall).
- Errors accumulate along the chain (drift); there is no loop closure.
- Uses `UniformTSDFVolume` (a fixed 3 m box), because `ScalableTSDFVolume` returned an empty mesh in Open3D 0.20.
- Colors are stored per voxel, so textures look blocky compared with the original images.

## What I learned
- A 4×4 transform holds the rotation R (top-left 3×3) and translation t (right column); chaining transforms is matrix multiplication.
- ICP needs a good starting guess: neighbouring frames align well, distant frames only roughly.
- With depth, translation is in real meters, unlike monocular visual odometry.
- Close objects seen from several views reconstruct well; far, noisy surfaces need many more frames.
- When a 3D window is empty, print the geometry first (number of points / triangles) to tell an empty result from a bad view.