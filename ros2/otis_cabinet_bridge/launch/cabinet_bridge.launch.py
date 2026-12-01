from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    share = get_package_share_directory("otis_cabinet_bridge")
    params = os.path.join(share, "config", "cabinet.yaml")
    return LaunchDescription([
        Node(
            package="otis_cabinet_bridge",
            executable="cabinet_bridge",
            name="otis_cabinet_bridge",
            output="screen",
            parameters=[params],
        )
    ])
