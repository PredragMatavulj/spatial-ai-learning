"""
Step by step look at feature matching between two frames: ORB keypoints ratio test, RANSAC, and the resulting camera motion. 
Press any key to go to the next step.
"""
import cv2
import numpy as np
from visual_odometry import Video, FOCAL_PX, VIDEO_PATH


FRAME_A = 100
FRAME_B = 110

def main():
    video = Video(VIDEO_PATH)
    try:
        frame_a = video.read_frame(FRAME_A)
        frame_b = video.read_frame(FRAME_B)

        gray_a = cv2.cvtColor(frame_a, cv2.COLOR_BGR2GRAY)
        gray_b = cv2.cvtColor(frame_b, cv2.COLOR_BGR2GRAY)

        orb = cv2.ORB_create(1000)
        kp_a, des_a = orb.detectAndCompute(gray_a, None)
        kp_b, des_b = orb.detectAndCompute(gray_b, None)

        keypoints = cv2.drawKeypoints(frame_a, kp_a, None, color=(0, 255, 0))
        cv2.imshow("keypoints", keypoints)
        cv2.waitKey(0)
        cv2.destroyAllWindows()

        bf = cv2.BFMatcher(cv2.NORM_HAMMING)
        matches = bf.knnMatch(des_a, des_b, k=2)
        good_matches = []
        for pair in matches:
            if pair[0].distance < 0.75 * pair[1].distance:
                good_matches.append(pair[0])

        # show matches side by side, connected - they should be basically horizontal lines
        img = cv2.drawMatches(frame_a, kp_a, frame_b, kp_b, good_matches, None)
        img = cv2.resize(img, None, fx=0.5, fy=0.5)
        cv2.imshow("matches", img)
        cv2.waitKey(0) 
        cv2.destroyAllWindows()

        # show side by side motions of best matches and of all matches: best matches show the direction of the video - good, but there are still outliers
        all_best = [pair[0] for pair in matches]
        cv2.imshow("all 1000", draw_motion(frame_b, kp_a, kp_b, all_best))
        cv2.imshow("ratio test", draw_motion(frame_b, kp_a, kp_b, good_matches))
        cv2.waitKey(0)
        cv2.destroyAllWindows()

        # removing the outliers using RANSAC
        pts_a = np.float32([kp_a[m.queryIdx].pt for m in good_matches])
        pts_b = np.float32([kp_b[m.trainIdx].pt for m in good_matches])

        K = np.array([[FOCAL_PX, 0, video.w / 2],
                    [0, FOCAL_PX, video.h / 2],
                    [0, 0, 1]])

        # run RANSAC
        E, mask = cv2.findEssentialMat(pts_a, pts_b, K, method=cv2.RANSAC, prob=0.999, threshold=3.0)

        filtered_good_matches = [m for m, is_good in zip(good_matches, mask.ravel()) if is_good == 1]
        print(f"RANSAC inliers: {len(filtered_good_matches)} / {len(good_matches)}")
        cv2.imshow("RANSAC inliers", draw_motion(frame_b, kp_a, kp_b, filtered_good_matches))
        cv2.waitKey(0)
        cv2.destroyAllWindows()

        _, R, t, _ = cv2.recoverPose(E, pts_a, pts_b, K, mask=mask)
        print(f"Rotation: R:\n{R}")
        print(f"Translation direction: {t}")

        t_length = np.linalg.norm(t)
        print(f"Length of t: {t_length}") # length is one - we cannot compute the distance from only one camera

    finally:
        video.release()
        cv2.destroyAllWindows()


def draw_motion(frame, kp_a, kp_b, matches):
    """Draw each match as a line from its position in frame A to frame B."""
    out = frame.copy()
    for m in matches:
        x1, y1 = map(int, kp_a[m.queryIdx].pt)
        x2, y2 = map(int, kp_b[m.trainIdx].pt)
        cv2.line(out, (x1, y1), (x2, y2), (0, 255, 0), 2)
        cv2.circle(out, (x2, y2), 3, (0, 0, 255), -1)   # red dot = where it ended up
    return cv2.resize(out, None, fx=0.5, fy=0.5)


if __name__ == "__main__":
    main()