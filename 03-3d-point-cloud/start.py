import matplotlib.pyplot as plt
import open3d as o3d
import numpy as np
import cv2
import copy

F = 525
CX = 319.5
CY = 239.5
VOXEL = 0.02          # downsampling for ICP: one point per 2 cm cube
ICP_DIST = 0.05       # ignore point pairs farther than 5 cm apart


def main():
    """
    data = o3d.data.SampleTUMRGBDImage()
    depth_scale = 5000
    depth = cv2.imread(data.depth_path, cv2.IMREAD_UNCHANGED)
    color = cv2.imread(data.color_path)

    pcd = depth_to_point_cloud(color, depth, depth_scale)
    o3d.visualization.draw_geometries([pcd])
    o3d.io.write_point_cloud("desk.ply", pcd)
    """

    data = o3d.data.SampleRedwoodRGBDImages()
    print(data.color_paths)   # list of 5 color images
    print(data.depth_paths)   # list of 5 depth images

    depth_scale = 1000  # Redwood depth is in millimeter
    n_frames = len(data.color_paths)

    """
    depth0 = cv2.imread(data.depth_paths[0], cv2.IMREAD_UNCHANGED)
    color0 = cv2.imread(data.color_paths[0])
    pcd0 = depth_to_point_cloud(color0, depth0, depth_scale)

    depth2 = cv2.imread(data.depth_paths[4], cv2.IMREAD_UNCHANGED)
    color2 = cv2.imread(data.color_paths[4])
    pcd2 = depth_to_point_cloud(color2, depth2, depth_scale)
    
    pcd0.paint_uniform_color([1, 0, 0])   # red
    pcd2.paint_uniform_color([0, 0, 1])   # blue
    o3d.visualization.draw_geometries([pcd0, pcd2]) # clouds are not aligned

    # aligning clouds
    small0 = pcd0.voxel_down_sample(VOXEL)   # downsample since the method is slow on 250000 points
    small2 = pcd2.voxel_down_sample(VOXEL)

    reg = o3d.pipelines.registration
    result = reg.registration_icp(
        small2, small0,
        max_correspondence_distance = ICP_DIST,  # ignore pairs farther than 5 cm apart
        init = np.eye(4),   # start guess: no motion
        estimation_method = reg.TransformationEstimationPointToPoint()
    )
    print(result.fitness, result.inlier_rmse, result.transformation)
    pcd2.transform(result.transformation)

    pcd0.paint_uniform_color([1, 0, 0])   # red
    pcd2.paint_uniform_color([0, 0, 1])   # blue
    o3d.visualization.draw_geometries([pcd0, pcd2]) # clouds are not aligned
    """
    reg = o3d.pipelines.registration

    # frame 0 is the reference for coordinates
    prev_pcd = load_frame(data, 0, depth_scale)
    prev_small = prev_pcd.voxel_down_sample(VOXEL)
    merged = copy.deepcopy(prev_pcd)
    T_total = np.eye(4)

    for i in range(1, n_frames):

        pcd = load_frame(data, i, depth_scale)
        small = pcd.voxel_down_sample(VOXEL)
    
        result = reg.registration_icp(
            small, prev_small,
            max_correspondence_distance = ICP_DIST,  # ignore pairs farther than 5 cm apart
            init = T_total,   # start guess: no motion
            estimation_method = reg.TransformationEstimationPointToPoint()
        )
        print(f"step {i} - Fitness: {result.fitness:.3f}, RMSE: {result.inlier_rmse:.4f}")

        T_step = result.transformation
        T_total = T_total @ T_step
        moved = copy.deepcopy(pcd)
        moved.transform(T_total)
        merged += moved
        prev_small = small

    merged = merged.voxel_down_sample(0.01)   # overlapping points pile up
    o3d.visualization.draw_geometries([merged])
    


def load_frame(data, i, depth_scale):
    depth_a = cv2.imread(data.depth_paths[i], cv2.IMREAD_UNCHANGED)
    color_a = cv2.imread(data.color_paths[i])
    return depth_to_point_cloud(color_a, depth_a, depth_scale)


def depth_to_point_cloud(color, depth, depth_scale, max_depth = 4.0):
    """Back-project a color + depth image pair into Open3D point cloud."""

    depth_m = depth.astype(np.float32) / depth_scale    # convert to meters

    v, u = np.indices(depth_m.shape)    # v = row index, u = column index, both 480×640

    valid = (depth_m > 0) & (depth_m < max_depth)
    X = (u - CX) * depth_m / F
    Y = (v - CX) * depth_m / F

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