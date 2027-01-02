# Docker commands for NUEVO

[First laptop session](../../docs/getting-started/laptop.md) · [Prepare the Pi](../../docs/guides/instructors.md) · [Read a ROS 2 topic](../README.md#explore-one-topic)

Run the laptop commands from `simulation/` and the Pi commands from the project root. Both use port 8000. Choose one setup per host.

## Choose a runtime

| Task | Laptop simulator | Raspberry Pi with hardware |
| --- | --- | --- |
| First build or update | `docker compose up --build --wait` | `docker compose -f ros2_ws/docker/docker-compose.rpi.yml up --build --wait` |
| Start again | `docker compose up --wait` | `docker compose -f ros2_ws/docker/docker-compose.rpi.yml up --wait` |
| Open a ROS 2 terminal | `docker compose exec ros2_runtime bash` | `./ros2_ws/docker/enter_ros2.sh rpi` |
| Inspect startup | `docker compose logs --tail 60` | `docker compose -f ros2_ws/docker/docker-compose.rpi.yml logs --tail 60` |
| Stop | `docker compose stop` | [Secure the robot](../../docs/guides/operation.md#end-a-session), then `docker compose -f ros2_ws/docker/docker-compose.rpi.yml stop` |

The [laptop entry point](../../simulation/compose.yaml) selects [the simulator](docker-compose.vm.yml), publishes the dashboard on `127.0.0.1:8000` and passes no robot devices through. From the project root, use `docker compose -f simulation/compose.yaml up --build --wait`. The [Pi file](docker-compose.rpi.yml) uses host networking and the Pi's hardware. Keep the Pi on a trusted network and change initial passwords before sharing access.

## What startup does

On the Pi, Docker Engine normally starts at boot. The NUEVO container starts manually by default (`NUEVO_RESTART_POLICY=no`). The [optional boot setup](../../docs/tutorials/04-dashboard.md#5-start-the-bridge-at-boot-optional) applies `unless-stopped` on one Pi. Run `up --wait` to apply a policy change to an existing container. The Pi shell helper also runs `up --wait` before opening a shell.

1. Docker builds the web dashboard with Node.js and installs ROS 2 Jazzy and the [Python dependencies](../../nuevo_ui/backend/pyproject.toml). The Pi image also includes the camera and vision dependencies.
2. The [entrypoint](entrypoint.robot.sh) uses `colcon`, the ROS build tool, to compile the selected workspace packages. Later starts reuse the cached build.
3. [ROS launch](../src/bridge/launch/bridge.launch.py) starts one bridge. The laptop simulator also starts mock LiDAR when enabled. MuJoCo provides its own scans. On the Pi, [launch sensors manually](../../docs/guides/operation.md#develop-with-two-terminals) or [opt into automatic startup](../../docs/guides/sensor-autostart.md). No student program starts. Opening a shell gives you access to these running nodes. Type `exit` to leave the shell.
4. [Compose waits](https://docs.docker.com/reference/cli/docker/compose/up/) for the dashboard and ROS-enabled bridge in the selected mode. **Healthy** means the software is available. On a Pi, use `./ros2_ws/docker/check_rpi_runtime.sh` and [check for advancing uptime](../../docs/getting-started/robot.md) to confirm the Mega is sending data.

## Change code and keep accounts

- **Python or ROS interfaces** · Edit the files on the host. From the project root, run `./ros2_ws/docker/restart.sh vm` or `./ros2_ws/docker/restart.sh rpi` to rebuild the workspace and reload the bridge. These helpers use Bash.
- **Dashboard, dependencies or Docker configuration** · Repeat the first build command. Docker serves the dashboard from its image. No host-side copy step is needed.
- **Outputs** · Inside Docker write plots, images and logs to `/runtime_output`. They appear in `ros2_ws/runtime_output/` on the host. The mounted source code is read-only.
- **Accounts** · The `ros2_runtime_data` volume contains `/data/users.json`. `ros2_build` and `ros2_install` hold generated files. Stop keeps all three. Avoid `down -v` because it deletes accounts along with the build cache. After a restart, sign in again.

### Upgrading an existing laptop simulator

The new simulator uses Compose project `nuevo-sim`. The earlier VM setup usually used `docker`, which is still the Pi project name. Check `docker compose ls -a` and `docker volume ls` before switching. Stop any old laptop instance using port 8000. Existing volumes stay in place.

To reuse an earlier **laptop-only** project named `docker`, use `docker compose -p docker up --build --wait` from `simulation/` and include `-p docker` in subsequent Compose commands on that laptop. Keep the Pi's project and accounts separate. From the project root, the explicit `-f ros2_ws/docker/docker-compose.vm.yml` path and `./ros2_ws/docker/enter_ros2.sh vm` still select the simulator.

## Optional MuJoCo simulator

For navigation tests on a Linux desktop, follow the [MuJoCo setup](../../simulation/mujoco/README.md). It uses the same dashboard port and a separate Compose project, `nuevo-mujoco`. The default laptop simulator needs no MuJoCo installation.

## Optional hardware

The Pi exposes `/dev` and read-only udev metadata. Device rules cover the Mega UART (`/dev/ttyAMA0` at 200000 baud), [USB LiDAR](../../docs/guides/lidar.md) and the [camera loopback](../host_camera/README.md) at `/dev/video10`. Devices can appear after startup.

ROS discovery stays on the local host with `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. The optional [Jetson positioning system](../src/global_gps/README.md) uses a separate [Compose file](docker-compose.jetson.yml) and TCP port 7777. It has its own startup procedure.

[Runtime troubleshooting](../../docs/ros2/troubleshooting.md) · [Integration tests](../../docs/ros2/integration_test.md) · [Simulator tests](../TEST_INSTRUCTIONS.md)
