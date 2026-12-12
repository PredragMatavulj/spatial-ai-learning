"""
Turns one color and depth image pair (TUM RGB-D sample) into a colored 3D point cloud.

Shows the cloud in a 3D window and saves desk.ply.
"""
import open3d as o3d
import numpy as np
import cv2

F = 525
CX = 319.5
CY = 239.5


def main():
    data = o3d.data.SampleTUMRGBDImage()
    depth_scale = 5000      # TUM depth: value / 5000 = meters
    depth = cv2.imread(data.depth_path, cv2.IMREAD_UNCHANGED)   # keep 16 bit
    color = cv2.imread(data.color_path)

    pcd = depth_to_point_cloud(color, depth, depth_scale)
    print(pcd)
    o3d.visualization.draw_geometries([pcd])
    o3d.io.write_point_cloud("desk.ply", pcd)


def depth_to_point_cloud(color, depth, depth_scale, max_depth = 4.0):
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