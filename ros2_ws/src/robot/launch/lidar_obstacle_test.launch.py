from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """Start the C1 scanner and robot program with the existing bridge.

    Confirm one /bridge and review main.py with an instructor before launch.
    This starts the current robot program and can cause motion. The legacy
    example is in robot/examples/legacy/lidar_obstacle_test.py.
    """
    return LaunchDescription([
        Node(
            package="rplidar_ros",
            executable="rplidar_c1_node",
            name="rplidar_node",
            output="screen",
            parameters=[{
                "channel_type":    "serial",
                "serial_port":     "/dev/rplidar",
                "serial_baudrate": 460800,
                "frame_id":        "laser_frame",
                "angle_compensate": True,
                "scan_mode":       "Standard",
            }],
        ),
        Node(
            package="robot",
            executable="robot",
            name="robot",
            output="screen",
        ),
    ])
