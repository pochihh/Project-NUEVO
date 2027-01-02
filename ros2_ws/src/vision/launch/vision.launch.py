from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("debug", default_value="false", choices=["true", "false"]),
        Node(
            package="vision",
            executable="vision_node",
            name="vision_node",
            prefix=["nice -n 10"],
            output="screen",
            parameters=[{
                "debug_save_enabled": ParameterValue(LaunchConfiguration("debug"), value_type=bool),
                "debug_save_only_on_detection": False,
            }],
        ),
    ])
