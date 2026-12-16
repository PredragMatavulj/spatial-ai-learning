"""Publishes frames of a video file as camera images.

Publishes:   /camera/image_raw  (sensor_msgs/Image) at 10 Hz
Parameters:  video_path (str), full path to the video
             skip_frames (int, default 2), frames skipped between published images
"""

import os
import cv2
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image


def main():
    rclpy.init()
    node = VideoPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


class VideoPublisher(Node):
    def __init__(self):
        super().__init__("video_publisher")
        self.declare_parameter("video_path", os.path.expanduser("~/ros2_ws/data/walk.mp4"))
        self.video_path = self.get_parameter("video_path").value
        self.cap = cv2.VideoCapture(self.video_path)
        if not self.cap.isOpened():
            raise FileNotFoundError(f"Could not open video: {self.video_path}")
        self.publisher = self.create_publisher(Image, "/camera/image_raw", 10)
        self.timer = self.create_timer(0.1, self.tick)
        self.bridge = CvBridge()
        self.declare_parameter("skip_frames", 2)
        self.skip_frames = self.get_parameter("skip_frames").value

    def tick(self):
        # 30 fps video, skip 2 → every 3rd frame; at 10 Hz this plays at real speed
        for _ in range(self.skip_frames):
            self.cap.grab()

        frame = self.read()
        if frame is None:
            self.get_logger().info("No more frames.")
            self.timer.cancel()
            return

        msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera_optical"
        self.publisher.publish(msg)

    def read(self):
        """Read the next frame. Returns None at the end of the video."""
        ret, frame = self.cap.read()
        if not ret:
            return None
        return frame


if __name__ == "__main__":
    main()