# Previous robot API

These files document the former flat `Robot` interface. Some examples start motors or reset faults automatically. Keep them off hardware. They are excluded from the installed ROS package and program selector.

- [API reference](API_REFERENCE.md) and [examples](examples/README.md)
- [State machine](robot_fsm.py), [task helpers](util.py) and [standalone scan conversion](lidar_scan.py)
- [Sample statechart](ai_codegen/test_UML.png) and [generated program](ai_codegen/uml_generated.py)

Use the [current API](../../../docs/reference/robot-api.md) and [numbered examples](../../../programs/examples/README.md) for new work.
