# ROS 2 workspace

[Simulate on a laptop](../docs/getting-started/laptop.md) · [Connect to a robot](../docs/getting-started/robot.md) · [Prepare a Pi](../docs/guides/instructors.md) · [Docker commands](docker/README.md)

## See what is running

A **package** contains code or message definitions. A **node** is a running program. Building the `robot` package makes your program available. Starting NUEVO leaves that program stopped.

| Running by default | Laptop | Raspberry Pi |
| --- | --- | --- |
| `/bridge` | Receives simulated Arduino messages | Receives Mega messages over the UART serial port |
| `/mock_lidar` | Publishes simulated scans on `/scan` | Off. A physical [LiDAR](../docs/guides/lidar.md) is optional. |

On a Pi, [launch the configured sensors](../docs/guides/operation.md#develop-with-two-terminals) in one terminal and rerun `ros2 run robot robot` in another. The sensors and the bridge can stay up while you edit your program.

The [shared bridge](../nuevo_ui/backend/nuevo_bridge) decodes each reading for the dashboard and ROS 2. A single bridge owns the serial link. Leave it running while you open additional terminals.

## Explore one topic

**Host terminal** · From the repository root, use `docker compose -f simulation/compose.yaml exec ros2_runtime bash` on a running laptop simulator or `./ros2_ws/docker/enter_ros2.sh rpi` on a prepared Pi.

**Inside Docker** · These commands only read data.

```sh
ros2 node list
ros2 interface show bridge_interfaces/msg/SystemState
ros2 topic echo /sys_state bridge_interfaces/msg/SystemState --once
ros2 topic list
ros2 topic info /sys_state
```

Find `uptime_ms` in the [message definition](src/bridge_interfaces/msg/SystemState.msg). Run the `ros2 topic echo` command twice and compare the values. `--once` ends the subscription after one message. Type `exit` to return to the host.

A **topic** carries repeated measurements or setpoints. A **service** returns a response to one request. For example, `/sys_power` carries voltage readings. The `/set_firmware_state` service reports whether a requested state change succeeded. The student API uses the service for startup and sends STOP on `/sys_cmd` during shutdown to preserve faults.

## Choose what to study next

| Package | Purpose |
| --- | --- |
| [bridge_interfaces](src/bridge_interfaces/) | Message and service definitions for the [wire protocol](../docs/reference/protocol/README.md) |
| [bridge](src/bridge/) | Converts Arduino readings into topics and routes commands back to the controller |
| [robot](src/robot/) | Python API and [examples](../programs/examples/) for student programs |
| [sensors](src/sensors/) | Sensor nodes, including the laptop's simulated LiDAR |
| [rplidar_ros](src/rplidar_ros/) | Physical LiDAR driver on the Pi |
| [vision](src/vision/README.md) | Camera and perception on the Pi |
| [global_gps](src/global_gps/README.md) | Optional Jetson positioning service |

Run `ros2 run robot robot` inside the container to read uptime from [programs/main.py](../programs/main.py). Check the [profile](../robots/README.md) and [motion precautions](../docs/guides/instructors.md#introduce-motion-deliberately) before using actuator examples.

[Node design](../docs/ros2/ros2_nodes_design.md) · [Bridge internals](../docs/ros2/bridge_runtime.md) · [Pi integration tests](../docs/ros2/integration_test.md) · [Native Ubuntu workflow](../docs/manual/MANUAL.md#67-native-ubuntu-2404-without-docker) · [Troubleshooting](../docs/ros2/troubleshooting.md)
