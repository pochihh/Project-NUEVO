import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from robot.config import in_simulation, load_profile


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
        lidar = load_profile().sensors.lidar
        if lidar.enabled:
            nodes.append(Node(
                package="sensors", executable="mock_lidar", output="screen",
                parameters=[vars(lidar)],
            ))
    elif os.getenv("NUEVO_AUTOSTART_SENSORS") == "1" and not in_simulation():
        path = get_package_share_path("sensors") / "launch" / "sensors.launch.py"
        nodes.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(path)),
            launch_arguments={"started_by_bridge": "true"}.items(),
        ))
    return LaunchDescription(nodes)
