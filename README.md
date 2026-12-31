![Project NUEVO — Navigation Unit for Education and Versatile Operations. Illustrated from the Rev. C PCB layout.](docs/images/nuevo.svg)

# Project NUEVO

Build a robot you can understand from the circuit board to the Python code. **NUEVO** pairs an Arduino Mega 2560 with a Raspberry Pi 5 on a custom controller board. You can inspect the robot in a browser, program it with ROS 2, or work directly on the firmware.

**4 dedicated DC motor channels** with encoder feedback · **4 stepper motors** · **16 servos** through a PCA9685 module

[See student-built robots](https://pochihh.github.io/ucla-162-gallery/) · [Explore the hardware](hardware/README.md) · [Browse the documentation](docs/README.md)

<!-- Photo P1. Replace this comment with the line below once the robot photo is available. Caption the actual board revision.
![A complete NUEVO robot showing the controller, drive wheels and wiring](docs/images/robot-overview.jpg)
-->

## Where are you starting?

| I have… | First project | What you'll see |
| --- | --- | --- |
| **A laptop** | [Run the simulated robot](docs/getting-started/laptop.md) | A dashboard and a live ROS 2 topic in Docker, with no hardware required |
| **An assembled robot** | [Connect without moving it](docs/getting-started/robot.md) | Live readings from the Mega and your first ROS 2 topic |
| **Parts or a different chassis** | [Plan a build](docs/getting-started/build.md) | Which parts you need, how they connect and what to check before power-up |

Teachers and mentors can use the [instructor checklist](docs/guides/instructors.md) to prepare a shared robot and decide when students are ready to test motion.

## Hardware capabilities

| Interface | What you can connect or measure |
| --- | --- |
| DC motors | 4 independent speed and direction outputs, each with a quadrature encoder input. The reference build uses [two external dual H-bridges](hardware/motor-drivers/README.md). |
| Steppers | 4 driver interfaces, each with step, direction and enable signals |
| Servos | 16 pulse-width modulation (PWM) outputs on an external PCA9685 module connected over I²C |
| Switches and indicators | 2 user buttons, 8 inputs shared between buttons and limit switches, indicator LEDs and addressable RGB lighting |
| Sensors and power | I²C expansion for devices such as an inertial measurement unit (IMU), plus battery, 5 V and servo supply monitoring |
| Raspberry Pi 5 | Serial link to the Mega, web dashboard and ROS 2, with optional [camera](ros2_ws/host_camera/README.md) and [LiDAR](docs/guides/lidar.md) |

The number of motors you can run at once depends on your drivers and power supply. Check the [build guide](docs/getting-started/build.md) before wiring them.

**Hardware status.** [Rev. C](hardware/nuevo-board/rev-c/README.md) is the current design and is awaiting assembled-board testing. [Rev. B](hardware/nuevo-board/rev-b/README.md) has its own drawings and pin tables. The reference build uses off-the-shelf motor drivers. A custom dual H-bridge is planned.

## Follow one signal through the robot

Watch **Uptime** on the dashboard. Every update has traveled from the Mega, across the board's serial connection, through the Pi and into your browser. A Python program can read that same measurement through ROS 2.

![The Mega exchanges messages with the Pi bridge. The bridge shares the same readings with the browser and ROS 2 programs.](docs/images/architecture.svg)

The Mega handles timing-sensitive work such as counting encoder pulses and regulating motors. The Pi can run a camera, plan a path or serve the dashboard while the Mega keeps those control loops running. A single bridge owns the serial connection, so the dashboard and a student program can observe the same robot together.

[Trace the message in source code](docs/reference/architecture.md) · [Read a button and change an LED](programs/examples/02_buttons_leds.py) · [Explore path following](programs/examples/09_path_following.py)

## Build on the platform

The two-wheel robot is one example. Keep its controller and change the chassis, add a gripper or use just the sensing and communication layers for a bench project.

<!-- Photo P7
![An example sensor or manipulator and its connection to the NUEVO controller](docs/images/robot-expansion.jpg)
-->

| Component | What you'll find |
| --- | --- |
| [Hardware](hardware/README.md) | Controller revisions, motor drivers, CAD and component datasheets |
| [Firmware](firmware/README.md) | Mega sketch, control loops, safety states and hardware tests |
| [Communication](docs/reference/protocol/README.md) | Serial framing, [message types](docs/reference/protocol/TLV_TypeDefs.json) and [payload layouts](docs/reference/protocol/TLV_Payloads.md) |
| [Web interface](nuevo_ui/README.md) | Browser controls, telemetry and the shared Python bridge |
| [Student programs](programs/README.md) | Edit [main.py](programs/main.py) and run the [examples](programs/examples/README.md) |
| [Robot profiles](robots/README.md) | Configure the differential drive and sensors for simulation and hardware |
| [ROS 2 workspace](ros2_ws/README.md) | Robot API, sensor and vision nodes, and Docker setup |
| [MuJoCo simulator](simulation/mujoco/README.md) | Test navigation with a virtual robot and LiDAR on a Linux desktop |

The [documentation archive](archive/README.md) contains earlier board pin tables, project plans and a snapshot of the course materials.

## Project origins

NUEVO grew out of robotics teaching in UCLA's MAE 162 course. The [project gallery](https://pochihh.github.io/ucla-162-gallery/) showcases work by student teams. The platform guides here stand on their own. Instructors maintain the [course manuals](https://github.com/pochihh/162D-E_Manuals_2027) separately.
