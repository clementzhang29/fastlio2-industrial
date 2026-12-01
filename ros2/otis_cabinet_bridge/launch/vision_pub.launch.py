from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("otis_cabinet_bridge")
    params = os.path.join(share, "config", "vision.yaml")
    return LaunchDescription([
        Node(
            package="otis_cabinet_bridge",
            executable="vision_pub_node",
            name="vision_pub_node",
            output="screen",
            parameters=[params],
        )
    ])
