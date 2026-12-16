import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'vo_ros'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*.rviz")),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Predrag Matavulj',
    maintainer_email='matavulj.predrag@gmail.com',
    description='Monocular visual odometry as ROS 2 nodes: video publisher, VO node, Path + TF, RViz launch.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'video_publisher = vo_ros.video_publisher:main',
            'vo_node = vo_ros.vo_node:main',
        ],
    },
)
