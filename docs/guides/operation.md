# Everyday operation on a prepared Pi

[First-time preparation](instructors.md) · [Check live data](../getting-started/robot.md) · [Docker reference](../../ros2_ws/docker/README.md)

## Start or inspect the bridge

**Pi terminal** · From the project root, check whether the service is running.

```bash
COMPOSE=ros2_ws/docker/docker-compose.rpi.yml
docker compose -f "$COMPOSE" ps
```

If it is stopped, start it with `docker compose -f "$COMPOSE" up --wait`. The Pi configuration launches the bridge automatically. Keep motion disabled. Verify [fresh uptime](../getting-started/robot.md) before running anything else.

To investigate startup trouble, read the latest messages with `docker compose -f "$COMPOSE" logs --tail 60 ros2_runtime`. Set `COMPOSE` again if you opened a new terminal.

## Inspect ROS 2

**Pi terminal** · Run `./ros2_ws/docker/enter_ros2.sh rpi`. Docker runs the project's ROS 2 tools in an isolated environment called a container. The helper opens a shell inside it and loads those tools.

**Inside Docker** · Run `ros2 node list` to see programs such as `/bridge`, then `ros2 topic list` to see the messages they exchange. Use `ros2 topic echo /sys_state bridge_interfaces/msg/SystemState --field uptime_ms` to watch the controller's clock. Ctrl+C stops the viewer. Type `exit` to return to the Pi.

## End a session

1. Stop the robot using its approved controls and confirm it is stationary. Secure the mechanism, isolate actuator power and end any motion programs. Closing the browser does not stop a robot.
2. If another group needs the shared bridge, leave it running. Otherwise, in the **Pi terminal** from the project root, run `docker compose -f ros2_ws/docker/docker-compose.rpi.yml stop`. This keeps user accounts and cached builds.
3. When powering down the whole system, save work and run `sudo poweroff` on the Pi. Wait for shutdown to complete before removing its supply. Follow the instructor's procedure for the actual power wiring.

For a missing UART, frozen readings or permission problems see [troubleshooting](../ros2/troubleshooting.md).
