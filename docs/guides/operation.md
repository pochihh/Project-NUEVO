# Everyday operation on a prepared Pi

[All documentation](../README.md) · [First-time preparation](instructors.md) · [Check live data](../getting-started/robot.md) · [Docker reference](../../ros2_ws/docker/README.md)

## Start or inspect the bridge

**Pi terminal** · From the project root, check whether the service is running.

```bash
COMPOSE=ros2_ws/docker/docker-compose.rpi.yml
docker compose -f "$COMPOSE" ps
```

If it is stopped, run `docker compose -f "$COMPOSE" up --wait`. This starts the bridge and dashboard together. By default you do this after each Pi boot. [Starting them at boot](../tutorials/04-dashboard.md#5-start-the-bridge-at-boot-optional) is a per-Pi setting. Keep motion disabled and verify [fresh uptime](../getting-started/robot.md) before running anything else.

To investigate startup trouble, read the latest messages with `docker compose -f "$COMPOSE" logs --tail 60 ros2_runtime`. Set `COMPOSE` again if you opened a new terminal.

## Inspect ROS 2

**Pi terminal** · Run `./ros2_ws/docker/enter_ros2.sh rpi`. Docker runs the project's ROS 2 tools in an isolated environment called a container. The helper opens a shell inside it and loads those tools.

**Inside Docker** · Run `ros2 node list` to see programs such as `/bridge`, then `ros2 topic list` to see the messages they exchange. Use `ros2 topic echo /sys_state bridge_interfaces/msg/SystemState --field uptime_ms` to watch the controller's clock. Ctrl+C stops the viewer. Type `exit` to return to the Pi.

## Develop with two terminals

[Open the Pi's project in VS Code](linux.md#find-the-project). Choose **Terminal → New Terminal** twice. In each terminal, enter the same container with `./ros2_ws/docker/enter_ros2.sh rpi`. Keep both terminals open while you edit files in Explorer. The bridge and dashboard keep running between trials.

**Terminal 1 · Sensors** — Set the [profile](../../robots/README.md) switches for the hardware you have, then run this inside Docker.

```sh
ros2 launch sensors sensors.launch.py
```

The launcher starts the enabled [C1 LiDAR](lidar.md), [GPS receiver](../../ros2_ws/src/global_gps/README.md#robot-side-setup-rpi-per-robot) and [vision node](../../ros2_ws/src/vision/README.md). The IMU uses the existing Arduino bridge. With all external sensors disabled, the command exits. Keep the launch running while you edit your program. Start only one copy of each driver.

**Terminal 2 · [Student program](../../programs/README.md)** — Check `ros2 node list` and confirm the required topics are publishing. Review [main.py](../../programs/main.py) and [motion precautions](instructors.md#introduce-motion-deliberately) before each run.

```sh
ros2 run robot robot
```

| What changed | What to restart |
| --- | --- |
| `programs/main.py` | Finish the program or press Ctrl+C in Terminal 2, verify the controller has stopped, then rerun the command. |
| Only `sensors` in `robots/my_robot.yaml` | Stop the program first. Press Ctrl+C in Terminal 1, save the profile and rerun the sensor launch. Check the topics before rerunning the program. |
| Drive, chassis or name | Stop both commands. From the Pi host, restart the [runtime](../../ros2_ws/docker/README.md#change-code-and-keep-accounts), then reopen both shells. |

For annotated vision images, use `ros2 launch sensors sensors.launch.py debug:=true` in Terminal 1 with vision enabled. If a sensor has no data, check its log here. A running bridge alone cannot confirm sensor readiness.

[Automatic sensor startup](sensor-autostart.md) is optional after tuning. The [laptop simulator](../getting-started/laptop.md) and [MuJoCo](../../simulation/mujoco/README.md) supply their own sensors.

## End a session

1. Stop the robot using its approved controls and confirm it is stationary. Secure the mechanism, isolate actuator power and end any motion programs. Stop manually launched sensors with Ctrl+C in Terminal 1. Closing the browser does not stop a robot.
2. Leave the bridge running if another group needs it or if you want automatic startup on the next boot. To keep it stopped, run `docker compose -f ros2_ws/docker/docker-compose.rpi.yml stop` in the **Pi terminal** from the project root. This preserves accounts and cached builds. With `unless-stopped`, a manual stop also prevents startup on reboot until you run `up --wait` again.
3. When powering down the whole system, save work and run `sudo poweroff` on the Pi. Wait for shutdown to complete before removing its supply. Follow the instructor's procedure for the actual power wiring.

For a missing UART, frozen readings or permission problems see [troubleshooting](../ros2/troubleshooting.md).
