# Prepare a shared robot

[Documentation](../README.md) · [Parts and assembly](../getting-started/build.md) · [Daily operation](operation.md)

Use this checklist when setting up a robot for the first time. For a session without electronics, start with the [laptop demo](../getting-started/laptop.md).

## Before students connect

- Record the physical [board revision](../../hardware/nuevo-board/README.md), driver model, supply, firmware version and repository commit. Check connector orientation, fuse, polarity, mechanical restraints and the physical means of removing actuator power. Keep the actuators isolated for communication tests.
- On the programming computer, [verify and upload the Mega sketch](../../firmware/README.md). If a board is already configured, check its version before replacing its firmware.
- On the Pi, use a supported 64-bit OS image appropriate for the hardware. Confirm networking, SSH access and a clean shutdown procedure. The host OS runs Docker. ROS 2 Jazzy is installed inside the runtime image. Prepare on a trusted network and restrict access to authorized operators.
- Put a copy of the project on the Pi. In a terminal on the Pi, change into the directory containing `ros2_ws/`. Keep this directory as the starting point for host commands.

## Configure the Pi once

Read [setup_rpi.sh](../../ros2_ws/setup_rpi.sh) before using it. It edits boot settings, frees the serial console, disables kernel SysRq, configures Docker and group access, and builds the dashboard using Node.js. These are administrator changes. Back up existing settings and review the script against your Pi image. If you manage these settings yourself, use the [UART guide](../ros2/rpi_setup.md) and [UI build instructions](../../nuevo_ui/README.md) instead.

**Pi terminal** · For a dedicated Pi where you have approved those changes, run the setup and check the summary for a completed frontend build before rebooting.

```bash
sudo bash ros2_ws/setup_rpi.sh
sudo reboot
```

Reconnect after reboot. From the project root, verify that the serial device and web page exist, then start the Pi configuration.

```bash
ls -l /dev/ttyAMA0 nuevo_ui/backend/static/index.html
docker compose -f ros2_ws/docker/docker-compose.rpi.yml up -d --build --wait
```

The first build can take several minutes. This configuration starts **one bridge** automatically. Verify the [idle connection](../getting-started/robot.md) and change initial account passwords before sharing access. Give students the Pi address and their own login.

## Introduce motion deliberately

1. Pick one operator. Check that nobody else is issuing commands and locate the physical power disconnect. Explain the difference between stopping a terminal command, stopping the robot and removing actuator power.
2. Review the [state machine and fault handling](../manual/MANUAL.md#9-safety-and-fault-handling). Check the actual [program loaded by the robot node](../../ros2_ws/src/robot/robot/main.py). The included program requests RUNNING and starts navigation.
3. Start with a read-only topic. Review [buttons and LEDs](../../ros2_ws/src/robot/robot/examples/user_io.py) before trying any movement. Check stop behavior in a secured setup before a supervised motion test.
4. Introduce [LiDAR](lidar.md), [camera](../../ros2_ws/host_camera/README.md) and [positioning](../../ros2_ws/src/global_gps/README.md) individually. End with a [safe shutdown](operation.md#end-a-session).
