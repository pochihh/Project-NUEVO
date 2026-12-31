import os

from launch import LaunchDescription
from launch.actions import Shutdown
from launch_ros.actions import Node


def generate_launch_description():
    nodes = [
        Node(
            package="bridge",
            executable="bridge",
            name="bridge",
            output="screen",
            on_exit=Shutdown(),
        )
    ]
    if os.getenv("NUEVO_MOCK_LIDAR") == "1":
        nodes.append(Node(package="sensors", executable="mock_lidar", output="screen"))
    return LaunchDescription(nodes)
