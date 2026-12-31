"""
orientation_fusion_demo.launch.py
=================================
Starts the orientation-fusion demo node.

Before launching, check that ros2 node list shows one /bridge.
Docker starts it automatically. This demo can move the robot.

The robot will spin in place, then stop and save a trajectory/heading plot
to ~/orientation_fusion_test_result.png. Enable the IMU in the selected profile.

Launch arguments:
    launch_robot_node  (default: true)  — set false to skip the demo
"""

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
