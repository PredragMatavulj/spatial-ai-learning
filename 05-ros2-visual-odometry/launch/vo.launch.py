import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    rviz_config = os.path.join(get_package_share_directory("vo_ros"), "rviz", "vo.rviz")

    return LaunchDescription([
        Node(package="vo_ros", executable="vo_node",
            parameters=[{"focal_px": 1000.0}]),
        Node(package="vo_ros", executable="video_publisher",
            parameters=[{"video_path": "/home/predrag/ros2_ws/data/walk.mp4", "skip_frames": 2}]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_config]),
    ])