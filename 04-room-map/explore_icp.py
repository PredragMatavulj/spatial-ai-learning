"""
Aligns two RGB-D frames with ICP and shows them before and after (red = target, blue = source).
"""
import open3d as o3d
import numpy as np
import cv2
from room_map import VOXEL, ICP_DIST, load_frame


FRAME_A = 0
FRAME_B = 2

def main():
    data = o3d.data.SampleRedwoodRGBDImages()

    pcd_a = load_frame(data, FRAME_A)
    pcd_b = load_frame(data, FRAME_B)
    
    pcd_a.paint_uniform_color([1, 0, 0])   # red
    pcd_b.paint_uniform_color([0, 0, 1])   # blue

    o3d.visualization.draw_geometries([pcd_a, pcd_b]) # clouds are not aligned

    # aligning clouds
    small_a = pcd_a.voxel_down_sample(VOXEL)   # downsample since the method is slow on 250000 points
    small_b = pcd_b.voxel_down_sample(VOXEL)

    reg = o3d.pipelines.registration
    result = reg.registration_icp(
        small_b, small_a,
        max_correspondence_distance = ICP_DIST,     # ignore pairs farther than 5 cm apart
        init = np.eye(4),                           # start guess: no motion
        estimation_method = reg.TransformationEstimationPointToPoint()
    )
    print(f"Fitness: {result.fitness:.3f}, RMSE: {result.inlier_rmse:.4f}\n{result.transformation}")
    pcd_b.transform(result.transformation)

    pcd_a.paint_uniform_color([1, 0, 0])   # red
    pcd_b.paint_uniform_color([0, 0, 1])   # blue
    o3d.visualization.draw_geometries([pcd_a, pcd_b]) 


if __name__ == "__main__":
    main()