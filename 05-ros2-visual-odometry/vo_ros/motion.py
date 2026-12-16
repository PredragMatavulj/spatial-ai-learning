"""Camera motion between two frames: ORB matching, ratio test, RANSAC, recoverPose."""

import cv2
import numpy as np


def estimate_motion(gray_a, gray_b, orb, bf, K):
    """Estimate the motion from frame A to frame B"""
    kp_a, des_a = orb.detectAndCompute(gray_a, None)
    kp_b, des_b = orb.detectAndCompute(gray_b, None)

    if des_a is None or des_b is None:
        return np.eye(3), np.zeros((3, 1))

    matches = bf.knnMatch(des_a, des_b, k=2)
    good_matches = []
    for pair in matches:
        if len(pair) == 2 and pair[0].distance < 0.75 * pair[1].distance:
            good_matches.append(pair[0])

    if len(good_matches) < 8:
        return np.eye(3), np.zeros((3, 1))   # not enough info: assume no motion

    # removing the outliers using RANSAC
    pts_a = np.float32([kp_a[m.queryIdx].pt for m in good_matches])
    pts_b = np.float32([kp_b[m.trainIdx].pt for m in good_matches])

    # run RANSAC
    E, mask = cv2.findEssentialMat(pts_a, pts_b, K, method=cv2.RANSAC, prob=0.999, threshold=3.0)
    _, R, t, _ = cv2.recoverPose(E, pts_a, pts_b, K, mask=mask)
    return R, t
