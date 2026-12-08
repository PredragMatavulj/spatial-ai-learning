"""
Estimating path from camera video.

Reads VIDEO_PATH, shows the video with the estimated path, and saves path_demo.mp4
Press q to exit.
"""
import cv2
import numpy as np


STEP = 3
SCALE = 5
START = (150, 570)
VIDEO_PATH = "walk.mp4" # record your own walking video, landscape, stabilization off
CANVAS_SIZE = 600
FOCAL_PX = 1000 # focal length in pixels, tuned by eye - real value needs calibration


def main():
    out = None
    video = Video(VIDEO_PATH)

    try:
        orb = cv2.ORB_create(1000)
        bf = cv2.BFMatcher(cv2.NORM_HAMMING)
        K = np.array([[FOCAL_PX, 0, video.w / 2],
                    [0, FOCAL_PX, video.h / 2],
                    [0, 0, 1]])

        prev_frame = video.read()
        prev_gray = cv2.cvtColor(prev_frame, cv2.COLOR_BGR2GRAY)
        scale = CANVAS_SIZE / prev_frame.shape[0]

        R_total = np.eye(3)
        t_total = np.zeros((3, 1))
        canvas = np.zeros((CANVAS_SIZE, CANVAS_SIZE, 3), dtype=np.uint8)   # black CANVAS_SIZExCANVAS_SIZE image
        prev_point = START  # for plotting the line position

        frame_idx = 0
        while True:
            frame = video.read()
            if frame is None:   # end of video
                break
            
            frame_idx += 1
            if frame_idx % STEP != 0:   # skip frames that aren't a multiple of STEP
                continue

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            R, t = estimate_motion(prev_gray, gray, orb, bf, K) 
            prev_gray = gray

            R_total = R @ R_total
            t_total = R @ t_total + t
            position = -R_total.T @ t_total      # where the camera is, in the first frame's coordinates

            # draw the trajectory estimated from the video
            px = START[0] + int(position[0, 0] * SCALE)
            py = START[1] - int(position[2, 0] * SCALE)
            point = (px, py)
            cv2.line(canvas, prev_point, point, (0, 255, 0), 2)
            prev_point = point

            # resize the frame 
            small = cv2.resize(frame, None, fx=scale, fy=scale)

            both = np.hstack([small, canvas])
            if out is None:
                h, w = both.shape[:2]
                out = cv2.VideoWriter("path_demo.mp4", cv2.VideoWriter_fourcc(*"mp4v"), 10, (w, h))
            out.write(both)
            cv2.imshow("video + path", both)

            if cv2.waitKey(1) & 0xFF == ord('q'):   # press q to quit
                break
    finally:
        video.release()
        cv2.destroyAllWindows()
        if out is not None:
            out.release()


class Video:
    def __init__(self, path):
        self.cap = cv2.VideoCapture(path)
        if not self.cap.isOpened():
            raise FileNotFoundError(f"Could not open video: {path}")
        self.w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))

    def read_frame(self, i):       # set + read, raise an error if ret is False
        self.cap.set(cv2.CAP_PROP_POS_FRAMES, i)   # move to frame
        ret, frame = self.cap.read() 
        if not ret:
            raise ValueError(f"Could not read frame {i}")
        return frame
    
    def release(self):
        self.cap.release()

    def read(self):
        """Read the next frame. Returns None at the end of the video."""
        ret, frame = self.cap.read()
        if not ret:
            return None
        return frame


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


if __name__ == "__main__":
    main()