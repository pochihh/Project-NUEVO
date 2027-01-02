import os

from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from robot.config import in_simulation, load_profile


def _include(package: str, filename: str) -> IncludeLaunchDescription:
    path = get_package_share_path(package) / "launch" / filename
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)))


def _launch_sensors(context):
    if in_simulation():
        return [LogInfo(msg="The simulator supplies its own sensors. Skipping Pi drivers.")]

    if os.getenv("NUEVO_AUTOSTART_SENSORS") == "1" and not context.launch_configurations.get(
        "started_by_bridge"
    ):
        return [LogInfo(msg="Sensor autostart is enabled. Check the bridge logs.")]

    sensors = load_profile(reload_sensors=True).sensors
    actions = []
    if sensors.lidar.enabled:
        actions.append(_include("rplidar_ros", "rplidar_c1.launch.py"))
    if sensors.gps.enabled:
        actions.append(Node(
            package="sensors",
            executable="robot_gps",
            output="screen",
            parameters=[{"tracked_tag_id": sensors.gps.tag_id}],
        ))
    if sensors.vision.enabled:
        actions.append(_include("vision", "vision.launch.py"))
    return actions or [LogInfo(msg="No external Pi sensors enabled in the robot profile.")]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument(
            "debug", default_value="false", choices=["true", "false"],
            description="Save annotated images when vision is enabled.",
        ),
        OpaqueFunction(function=_launch_sensors),
    ])
