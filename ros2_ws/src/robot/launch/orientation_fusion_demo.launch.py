"""This demo spins the robot. Check clearance and enable the IMU in the selected profile."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "launch_robot_node",
                default_value="true",
                description=(
                    "Set to false to skip the demo."
                ),
            ),
            Node(
                package="robot",
                executable="orientation_fusion_demo",
                name="robot",
                output="screen",
                condition=IfCondition(LaunchConfiguration("launch_robot_node")),
            ),
        ]
    )
