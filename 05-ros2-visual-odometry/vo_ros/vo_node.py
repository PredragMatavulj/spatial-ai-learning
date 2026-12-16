"""Visual odometry node.

Subscribes:  /camera/image_raw  (sensor_msgs/Image)
Publishes:   /vo/path           (nav_msgs/Path), the trajectory so far
Parameters:  focal_px (float, default 1000.0), focal length in pixels
"""

import cv2
import rclpy
import numpy as np
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from vo_ros.motion import estimate_motion
from nav_msgs.msg import Path 
from scipy.spatial.transform import Rotation
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped, PoseStamped

CAM_TO_ROS = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)


def main():
    rclpy.init()
    node = VO()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


class VO(Node):
    def __init__(self):
        super().__init__("vo_node")
        self.sub = self.create_subscription(Image, "/camera/image_raw", self.on_image, 10)
        self.bridge = CvBridge()
        self.prev_gray = None
        self.R_total = np.eye(3)
        self.t_total = np.zeros((3, 1))
        self.orb = cv2.ORB_create(1000)
        self.bf = cv2.BFMatcher(cv2.NORM_HAMMING)
        self.path_pub = self.create_publisher(Path, "/vo/path", 10)
        self.path = Path()
        self.path.header.frame_id = "odom"
        self.tf_broadcaster = TransformBroadcaster(self)
        self.declare_parameter("focal_px", 1000.0)                       # name + default value
        self.focal_px = self.get_parameter("focal_px").value

    def on_image(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        if self.prev_gray is None:
            self.K = np.array([[self.focal_px, 0, msg.width / 2],
                            [0, self.focal_px, msg.height / 2],
                            [0, 0, 1]])
            self.prev_gray = gray
            return

        R, t = estimate_motion(self.prev_gray, gray, self.orb, self.bf, self.K)
        self.prev_gray = gray

        self.R_total = R @ self.R_total
        self.t_total = R @ self.t_total + t
        position = -self.R_total.T @ self.t_total

        self.get_logger().debug(f"x={position[0,0]:.1f}  y={position[1,0]:.1f}  z={position[2,0]:.1f}")

        pose = self.make_pose(position, msg.header.stamp)

        tfs = TransformStamped()
        tfs.header.stamp = msg.header.stamp
        tfs.header.frame_id = "odom"
        tfs.child_frame_id = "camera_optical"
        p = pose.pose.position
        tfs.transform.translation.x = p.x
        tfs.transform.translation.y = p.y
        tfs.transform.translation.z = p.z
        tfs.transform.rotation = pose.pose.orientation
        self.tf_broadcaster.sendTransform(tfs)

        self.path.poses.append(pose)
        self.path.header.stamp = msg.header.stamp
        self.path_pub.publish(self.path)

    def make_pose(self, position, stamp):
        pose = PoseStamped()
        pose.header.stamp = stamp
        pose.header.frame_id = "odom"

        # change camera axes (x right, y down, z forward) to ROS axes (x forward, y left, z up)
        p_ros = CAM_TO_ROS @ position
        x, y, z = p_ros.ravel()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.position.z = float(z)

        R_ros = CAM_TO_ROS @ self.R_total.T
        qx, qy, qz, qw = Rotation.from_matrix(R_ros).as_quat()
        pose.pose.orientation.x = float(qx)
        pose.pose.orientation.y = float(qy)
        pose.pose.orientation.z = float(qz)
        pose.pose.orientation.w = float(qw)

        return pose


if __name__ == "__main__":
    main()
