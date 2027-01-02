# Project NUEVO archive

Historical documents and programs are grouped by component. For current setup and operating instructions, see the [project guides](../docs/README.md).

## Hardware

| Component | Revision | Document |
| --- | --- | --- |
| NUEVO controller board | A | [GPIO pin assignments](hardware/nuevo-board/pin_table_rev_A.md) |
| NUEVO controller board | B | [GPIO pin assignments](hardware/nuevo-board/pin_table_rev_B.md) |

Check the [revision printed on your board](../hardware/nuevo-board/README.md) before using a table. The [firmware pin map](../firmware/arduino/src/pins.h) shows the assignments compiled into the current sketch.

## ROS 2 development notes

These notes describe earlier proposals and implementation work. Use the [ROS 2 workspace guide](../ros2_ws/README.md) for current instructions.

- [Dashboard and path planning proposal](ros2_ws/update_plan.md)
- [Implementation plan and review](ros2_ws/impl_plan.md)
- [Stall detection proposal for the position fusion test](ros2_ws/stall_detection_todo.md)

## Previous robot software

- [Lane navigation](programs/lane_navigation.py) used the internal planner, reset odometry and drove on a button press. It is outside the program selector. For current navigation, see [examples 09 and 10](../programs/examples/README.md).
- [Flat Python API, examples and generated statechart](ros2_ws/robot/README.md) preserve the earlier programming interface.

## Course materials

The [original lab manuals](https://github.com/pochihh/Project-NUEVO/tree/b73ee954d0247c3cf26cdd1499e62b4fab88f567/docs/lab_manual) remain available in the project history. Check the [course repository](https://github.com/pochihh/162D-E_Manuals_2027) for current assignments.
