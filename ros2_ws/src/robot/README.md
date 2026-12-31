# Robot package

Start with [programs/main.py](../../../programs/main.py) and the [Robot API](../../../docs/reference/robot-api.md). Each program receives one `Robot`. The same program runs on the Pi, laptop simulator and MuJoCo.

| Where | Responsibility |
| --- | --- |
| [robot_node.py](robot/robot_node.py) | Load the selected program, spin ROS 2 and shut down on exit. |
| [config.py](robot/config.py) | Validate the selected [robot profile](../../../robots/README.md). |
| [robot.py](robot/robot.py) | Assemble the components and manage the shared lifetime. |
| [components/](robot/components/) | Commands, live state and callbacks for each part of the robot. Start with [system](robot/components/system.py) for startup or [drive](robot/components/drive.py) for wheel commands. |
| [algorithms/](robot/algorithms/) | Path planning, obstacle tracking and sensor fusion without ROS. |
| [internal/](robot/internal/) | ROS connections, fixed board channels, wire modes and controller constants. |

[Run tests](../../TEST_INSTRUCTIONS.md) · [Examples](../../../programs/examples/README.md) · [Former API and examples](../../../archive/ros2_ws/robot/README.md)
