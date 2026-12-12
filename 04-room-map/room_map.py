"""
Builds a 3D map of a room from five RGB-D frames (Redwood sample).

Each frame is turned into a point cloud, aligned to the previous frame with ICP,
and fused into a TSDF volume. Shows the merged point cloud, then the extracted 
mesh, and saves the mesh as room_mesh.ply.
"""
import open3d as o3d
import numpy as np
import copy
import cv2

# camera intrinsics (Redwood / PrimeSense)
F = 525
CX = 319.5
CY = 239.5
WIDTH = 640
HEIGHT = 480

# other constants
VOXEL = 0.02          # downsampling for ICP: one point per 2 cm cube
ICP_DIST = 0.05       # ignore point pairs farther than 5 cm apart
SHOW_GEOMETRY_ONLY = False   # True: grey mesh, to judge the shape without colors
DEPTH_SCALE = 1000  # Redwood: millimeters
MAX_DEPTH = 4.0
TSDF_LENGTH = 3.0        # side of the cube of space that gets mapped, in meters
TSDF_RESOLUTION = 256    # voxels per side (3 m / 256 ≈ 1.2 cm per voxel)
TSDF_TRUNC = 0.04        # only voxels within this distance of a surface are updated
TSDF_ORIGIN = np.array([-1.5, -1.5, 0.0])   # where the cube's corner is, in frame-0 coordinates


def main():
    data = o3d.data.SampleRedwoodRGBDImages()
    n_frames = len(data.color_paths)

    reg = o3d.pipelines.registration

    # the volume and camera description for TSDF fusion
    integ = o3d.pipelines.integration
    volume = integ.UniformTSDFVolume(
        length=TSDF_LENGTH,                        # a 3 m cube of space...
        resolution=TSDF_RESOLUTION,        # ...split into 256 voxels per side (~1.2 cm each)
        sdf_trunc=TSDF_TRUNC,                    # take into account only 4 cm around the surface
        color_type=integ.TSDFVolumeColorType.RGB8,
        origin=TSDF_ORIGIN
    )
    intrinsic =o3d.camera.PinholeCameraIntrinsic(WIDTH, HEIGHT, F, F, CX, CY)    

    # frame 0 is the reference for coordinates
    prev_pcd = load_frame(data, 0)
    prev_small = prev_pcd.voxel_down_sample(VOXEL)
    merged = copy.deepcopy(prev_pcd)
    T_total = np.eye(4)
    integrate_into_volume(data, 0, volume, intrinsic, T_total)

    for i in range(1, n_frames):
        pcd = load_frame(data, i)
        small = pcd.voxel_down_sample(VOXEL)
    
        result = reg.registration_icp(
            small, prev_small,
            max_correspondence_distance=ICP_DIST,   # ignore pairs farther apart than ICP_DIST
            init=np.eye(4),                         # start guess: no motion
            estimation_method=reg.TransformationEstimationPointToPoint()
        )
        print(f"step {i} - Fitness: {result.fitness:.3f}, RMSE: {result.inlier_rmse:.4f}")

        T_step = result.transformation
        T_total = T_total @ T_step
        moved = copy.deepcopy(pcd)
        moved.transform(T_total)
        merged += moved
        prev_small = small

        integrate_into_volume(data, i, volume, intrinsic, T_total)

    merged = merged.voxel_down_sample(0.01)   # overlapping points pile up
    o3d.visualization.draw_geometries([merged])

    mesh = volume.extract_triangle_mesh()
    mesh.compute_vertex_normals()
    o3d.io.write_triangle_mesh("room_mesh.ply", mesh)
    if SHOW_GEOMETRY_ONLY:
        mesh.paint_uniform_color([0.7, 0.7, 0.7])   # gray
    o3d.visualization.draw_geometries([mesh])


def integrate_into_volume(data, i, volume, intrinsic, T_total):
    """Fuse fram i into the TSDF volume, using its pose T_total (frame i -> frame 0)."""
    color = o3d.io.read_image(data.color_paths[i])
    depth = o3d.io.read_image(data.depth_paths[i])
    rgbd = o3d.geometry.RGBDImage.create_from_color_and_depth(
        color, depth, depth_scale=DEPTH_SCALE, depth_trunc=MAX_DEPTH, convert_rgb_to_intensity=False
    )
    volume.integrate(rgbd, intrinsic, np.linalg.inv(T_total))   # T_total moves points camera -> map, integrate wants oposite, hence inv


def load_frame(data, i):
    """Load color + depth image i and turn them into a point cloud."""
    depth = cv2.imread(data.depth_paths[i], cv2.IMREAD_UNCHANGED)
    color = cv2.imread(data.color_paths[i])
    return depth_to_point_cloud(color, depth)


def depth_to_point_cloud(color, depth, depth_scale=DEPTH_SCALE, max_depth=MAX_DEPTH):
    """Back-project a color + depth image pair into Open3D point cloud."""

    depth_m = depth.astype(np.float32) / depth_scale    # convert to meters

    v, u = np.indices(depth_m.shape)    # v = row index, u = column index, both 480×640

    valid = (depth_m > 0) & (depth_m < max_depth)
    X = (u - CX) * depth_m / F
    Y = (v - CY) * depth_m / F

    X = X[valid]
    Y = Y[valid]
    Z = depth_m[valid]

    points = np.column_stack([X, Y, Z])
    color_rgb = cv2.cvtColor(color, cv2.COLOR_BGR2RGB)
    colors = color_rgb[valid] / 255    # scale to 0-1 for open3d

    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    pcd.colors = o3d.utility.Vector3dVector(colors)
    pcd, _ = pcd.remove_statistical_outlier(nb_neighbors=20, std_ratio=2.0)

    return pcd


if __name__ == "__main__":
    main()