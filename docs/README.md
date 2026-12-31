# Learn with NUEVO

[Project overview](../README.md) · [Hardware](../hardware/README.md) · [Instructor preparation](guides/instructors.md) · [Documentation archive](../archive/README.md)

## Start with what you have

- **Laptop only** — [Run a simulated robot](getting-started/laptop.md) and compare the same reading in your browser and ROS 2.
- **Assembled robot** — [Check the real connection](getting-started/robot.md) and discover where the browser gets its readings.
- **New build** — [Choose parts and plan assembly](getting-started/build.md) with the wiring and revision checks for your hardware.

## From a reading to a program

Open [your starter program](../programs/main.py), try a [worked example](../programs/examples/README.md) or [adapt the robot profile](../robots/README.md).

| Milestone | Try this | What you learn |
| --- | --- | --- |
| 1. Observe | Find **Arduino → Uptime** in the browser. | How to tell if data is changing |
| 2. Trace | [Follow uptime from the Mega to the Pi](reference/architecture.md). | What firmware, a bridge and a protocol do |
| 3. Listen | Read the counter on a [laptop](getting-started/laptop.md#4-read-the-same-clock-in-ros-2) or a [prepared robot](getting-started/robot.md#read-your-first-ros-2-topic). | How one program publishes a topic and another subscribes |
| 4. Respond | Read [the button and LED example](../programs/examples/02_buttons_leds.py). Predict what changes when you press a button. | How a Python function turns inputs into actions |
| 5. Move | Review [safety and faults](manual/MANUAL.md#9-safety-and-fault-handling) with an instructor before trying [motion basics](../programs/examples/07_differential_drive.py). | How feedback, stopping and state changes work |
| 6. Explore | Study [sensor coordinates](reference/coordinates.md), [LiDAR](guides/lidar.md) or [vision](../ros2_ws/src/vision/README.md). | How to extend the same system to a different robot |

The laptop simulator covers the first three steps with no hardware. For navigation tests on a Linux desktop, use the [MuJoCo simulator](../simulation/mujoco/README.md). Treat every runnable robot example as potentially capable of moving hardware.

## Set up and troubleshoot

| Task | Guide |
| --- | --- |
| Prepare a Pi, flash firmware and check startup | [Instructor checklist](guides/instructors.md) · [Arduino build and upload](../firmware/README.md) · [Pi UART and camera](ros2/rpi_setup.md) |
| Start, inspect or stop the Pi runtime | [Everyday operation](guides/operation.md) · [Docker reference](../ros2_ws/docker/README.md) |
| Recover from missing data or a failed startup | [Connection checks](getting-started/robot.md#when-a-check-fails) · [ROS 2 troubleshooting](ros2/troubleshooting.md) · [Read-only Pi filesystem](guides/rpi_readonly_filesystem_fix.md) |
| Work with additional devices | [Camera service](../ros2_ws/host_camera/README.md) · [LiDAR](guides/lidar.md) · [Global positioning](../ros2_ws/src/global_gps/README.md) |

## Engineering references

- **Electronics** — [Board revisions](../hardware/nuevo-board/README.md), [drivers](../hardware/motor-drivers/README.md), [mechanical model](../hardware/mechanical/README.md) and the [Rev. B board and firmware manual](manual/MANUAL.md).
- **Embedded control** — [Firmware architecture and subsystem notes](../firmware/docs/README.md), [configuration](../firmware/arduino/src/config.h) and [tests](../firmware/tests/README.md).
- **Communication** — [Protocol behavior](reference/COMMUNICATION_PROTOCOL.md), [numeric IDs](../tlv_protocol/TLV_TypeDefs.json), [payloads](../tlv_protocol/TLV_Payloads.md) and [design conventions](reference/DESIGN_GUIDELINES.md).
- **Software** — [Web UI and bridge](../nuevo_ui/README.md), [ROS 2 internals](ros2/README.md), [robot API](../ros2_ws/src/robot/README.md) and [examples](../programs/examples/README.md).
