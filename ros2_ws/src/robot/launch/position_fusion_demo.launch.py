"""
position_fusion_demo.launch.py
==============================
Starts the position-fusion demo node.

Before launching, check that ros2 node list shows one /bridge.
Docker starts it automatically. This demo can move the robot.

The robot will drive in a straight line for DRIVE_DISTANCE_MM, then stop and
save a position/trajectory plot to ~/position_fusion_test_result.png.

Tune parameters directly in
robot/examples/legacy/position_fusion_demo.py before running.
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="robot",
                executable="position_fusion_demo",
                name="robot",
                output="screen",
            ),
            Node(
                package="sensors",
                executable="robot_gps",
                name="robot_gps",
                output="screen",
            ),
        ]
    )
