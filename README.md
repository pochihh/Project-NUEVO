![Project NUEVO — Navigation Unit for Education and Versatile Operations. Illustrated from the Rev. C PCB layout.](docs/images/nuevo.svg)

# Project NUEVO

Build a robot you can understand from the circuit board to the Python code. **NUEVO** pairs an Arduino Mega 2560 with a Raspberry Pi 5 on a custom controller board. You can inspect the robot in a browser, program it with ROS 2, or work directly on the firmware.

[See student-built robots](https://pochihh.github.io/ucla-162-gallery/) · [Explore the hardware](hardware/README.md) · [Browse the documentation](docs/README.md)

<!-- Photo P1. Replace this comment with the line below once the robot photo is available. Caption the actual board revision.
![A complete NUEVO robot showing the controller, drive wheels and wiring](docs/images/robot-overview.jpg)
-->

## Where are you starting?

| I have… | First project | What you'll see |
| --- | --- | --- |
| **A laptop** | [Run the simulated robot](docs/getting-started/laptop.md) | A working dashboard without a board, Docker or ROS 2 |
| **An assembled robot** | [Connect without moving it](docs/getting-started/robot.md) | Live readings from the Mega and your first ROS 2 topic |
| **Parts or a different chassis** | [Plan a build](docs/getting-started/build.md) | Which parts you need, how they connect and what to check before power-up |

Teachers and mentors can use the [instructor checklist](docs/guides/instructors.md) to prepare a shared robot and decide when students are ready to test motion.

## Follow one signal through the robot

Watch **Uptime** on the dashboard. Every update has traveled from the Mega, across the board's serial connection, through the Pi and into your browser. A Python program can read that same measurement through ROS 2.

![The Mega exchanges messages with the Pi bridge. The bridge shares the same readings with the browser and ROS 2 programs.](docs/images/architecture.svg)

The Mega handles timing-sensitive work such as counting encoder pulses and regulating motors. The Pi can run a camera, plan a path or serve the dashboard while the Mega keeps those control loops running. A single bridge owns the serial connection, so the dashboard and a student program can observe the same robot together.

[Trace the message in source code](docs/reference/architecture.md) · [Read a button and change an LED](ros2_ws/src/robot/robot/examples/user_io.py) · [Explore path following](ros2_ws/src/robot/robot/examples/pure_pursuit.py)

## Build on the platform

The two-wheel robot is one example. Keep its controller and change the chassis, add a gripper or use just the sensing and communication layers for a bench project.

<!-- Photo P7
![An example sensor or manipulator and its connection to the NUEVO controller](docs/images/robot-expansion.jpg)
-->

| Component | What you'll find |
| --- | --- |
| [Hardware](hardware/README.md) | Controller revisions, motor drivers, CAD and component datasheets |
| [Firmware](firmware/README.md) | Mega sketch, control loops, safety states and hardware tests |
| [Communication](docs/reference/COMMUNICATION_PROTOCOL.md) | Serial framing, [message types](tlv_protocol/TLV_TypeDefs.json) and [payload layouts](tlv_protocol/TLV_Payloads.md) |
| [Web interface](nuevo_ui/README.md) | Browser controls, telemetry and the shared Python bridge |
| [ROS 2 workspace](ros2_ws/README.md) | Robot API, examples, sensor and vision nodes, and Docker setup |

**Hardware status.** [Rev. C](hardware/nuevo-board/rev-c/README.md) is the current design and is awaiting assembled-board testing. [Rev. B](hardware/nuevo-board/rev-b/README.md) has its own drawings and pin tables. The reference build uses off-the-shelf motor drivers. A custom dual H-bridge is planned.

## Project origins

NUEVO grew out of robotics teaching in UCLA's MAE 162 course. The [project gallery](https://pochihh.github.io/ucla-162-gallery/) showcases work by student teams. The platform guides here stand on their own. Instructors maintain the [course manuals](https://github.com/pochihh/162D-E_Manuals_2027) separately.
