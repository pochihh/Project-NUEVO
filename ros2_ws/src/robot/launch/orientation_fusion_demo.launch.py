"""
orientation_fusion_demo.launch.py
=================================
Starts the orientation-fusion demo node.

Before launching, check that ros2 node list shows one /bridge.
Docker starts it automatically. This demo can move the robot.

The robot will spin in place, then stop and save a trajectory/heading plot
to ~/fusion_test_result.png.

Launch arguments:
    launch_robot_node  (default: true)  — set false if the robot node is
                                          already running and you only want
                                          to attach the test runner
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
                    "Set to false if the robot node is already running and you "
                    "only want to attach the test runner."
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
