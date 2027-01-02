# NUEVO documentation

[Project overview](../README.md) · [Tutorials](#tutorials) · [Programming](#write-a-program) · [Setup and troubleshooting](#set-up-and-troubleshoot) · [Engineering references](#engineering-references)

The shared guides and references live in `docs/`. The links below also take you to each component’s own README for its files, setup and tests.

## Tutorials

For a new build, [choose your parts](getting-started/build.md) and check your board revision first. Each tutorial lists what you need, the steps to follow and what to verify before continuing.

1. [Inspect the controller and measure the power rails](tutorials/01-power.md) with the Pi and Mega disconnected.
2. [Test the Arduino on its own](tutorials/02-arduino.md) with the Serial Monitor and individual device sketches.
3. [Set up the Raspberry Pi](tutorials/03-raspberry-pi.md), write the microSD card, clone your fork and build the ROS 2 image.
4. [Connect the dashboard](tutorials/04-dashboard.md), check live data and optionally [start the bridge at boot](tutorials/04-dashboard.md#5-start-the-bridge-at-boot-optional).
5. [Write your first ROS 2 program](tutorials/05-first-ros2-program.md) and react to a button press.
6. [Fit and check the wheels](tutorials/06-wheels.md), measure the chassis and set up the robot profile.
7. [Drive to a tape mark and turn](tutorials/07-first-drive.md). Compare wheel odometry with a ruler.
8. [Give the robot a memory](tutorials/08-state-machines.md) with buttons, an LED and a state machine.
9. [Follow a route](tutorials/09-navigation.md) and optionally use LiDAR to navigate to a destination.
10. [Drive to a station and wave](tutorials/10-station-signal.md) with a small servo arm.

**No wheels yet?** After Tutorial 5, try [the LED state machine](tutorials/08-state-machines.md) with actuator power off. Return to Tutorial 6 before attempting any driving task.

**Side tutorials** · [Linux and VS Code](guides/linux.md) shows how to connect with Remote - SSH, edit files on the Pi and run commands inside Docker. [Git](guides/git.md) covers forks, commits and moving changes between computers.

**Using a prepared robot?** Start with the [read-only connection check](getting-started/robot.md), then go to [Tutorial 5](tutorials/05-first-ros2-program.md).

**Laptop only?** Follow the separate [simulator walkthrough](getting-started/laptop.md). You can run Python, see the dashboard and listen to ROS 2 topics without robot hardware.

## Write a program

Start with **Arduino → Uptime** in the dashboard. [Trace that reading](reference/architecture.md) from the Mega to the Pi, then read it in Python on a [laptop](getting-started/laptop.md#5-read-uptime-in-python) or a [prepared Pi](guides/operation.md#develop-with-two-terminals).

| Task | Where to go |
| --- | --- |
| Edit and rerun your program | [First program](../programs/README.md) · [main.py](../programs/main.py) · [Robot API](reference/robot-api.md) |
| Try a feature without changing your program | [Examples and simulator support](../programs/examples/README.md) · [Buttons and LEDs](../programs/examples/02_buttons_leds.py) · [Station signal](../programs/examples/13_station_signal.py) |
| Configure the drive and sensors | [Robot profile](../robots/README.md) · [Sensor coordinates and offsets](reference/coordinates.md) |
| [Design a mission](guides/statecharts/README.md) | [State machine example](../programs/examples/06_state_machine.py) · [Draw a statechart](guides/statecharts/uml_statechart_guide.md) · [Generate Python with an AI assistant](guides/statecharts/ai_agent_codegen.md) |
| Test navigation in simulation | [Choose a simulator](../simulation/README.md) · [MuJoCo on Linux](../simulation/mujoco/README.md) |

**Before running on hardware**, review the program, [motion checks](guides/instructors.md#introduce-motion-deliberately) and [fault handling](manual/MANUAL.md#9-safety-and-fault-handling) with an instructor. Motion examples can start as soon as you run them.

## Set up and troubleshoot

| Task | Guide |
| --- | --- |
| Prepare a Pi, flash firmware and check startup | [Instructor checklist](guides/instructors.md) · [Arduino build and upload](../firmware/README.md) · [Pi UART and camera](ros2/rpi_setup.md) |
| Start, inspect or stop the Pi runtime | [Everyday operation](guides/operation.md) · [Two-terminal workflow](guides/operation.md#develop-with-two-terminals) · [Optional sensor autostart](guides/sensor-autostart.md) |
| Recover from missing data or a failed startup | [Laptop checks](getting-started/laptop.md#if-something-goes-wrong) · [Robot checks](getting-started/robot.md#when-a-check-fails) · [Docker and ROS 2](ros2/troubleshooting.md) · [Read-only Pi filesystem](guides/rpi_readonly_filesystem_fix.md) |
| Work with additional devices | [Camera service](../ros2_ws/host_camera/README.md) · [Vision](../ros2_ws/src/vision/README.md) · [LiDAR](guides/lidar.md) · [Global positioning](../ros2_ws/src/global_gps/README.md) |

## Engineering references

- **Hardware** — [Hardware overview](../hardware/README.md), [board revisions](../hardware/nuevo-board/README.md), [drivers](../hardware/motor-drivers/README.md), [mechanical model](../hardware/mechanical/README.md) and the [Rev. B board and firmware manual](manual/MANUAL.md).
- **Embedded control** — [Firmware architecture and subsystem notes](../firmware/docs/README.md), [configuration](../firmware/arduino/src/config.h) and [tests](../firmware/tests/README.md).
- **Communication** — [Protocol behavior](reference/protocol/README.md), [numeric IDs](reference/protocol/TLV_TypeDefs.json), [payloads](reference/protocol/TLV_Payloads.md), [Python codec](../nuevo_ui/backend/tlvcodec/docs/README.md) and [design conventions](reference/DESIGN_GUIDELINES.md).
- **Dashboard** — [Web UI and bridge](../nuevo_ui/README.md) and [backend architecture](../nuevo_ui/docs/architecture.md).
- **ROS 2** — [Workspace](../ros2_ws/README.md), [Docker commands](../ros2_ws/docker/README.md), [robot package](../ros2_ws/src/robot/README.md), [node design and integration](ros2/README.md) and [tests](../ros2_ws/TEST_INSTRUCTIONS.md).

[Editable figure sources](images/README.md) · [Previous pin tables, software and project plans](../archive/README.md)
