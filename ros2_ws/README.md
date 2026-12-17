# ROS2 Workspace

This folder contains the ROS2 side of Project NUEVO.

The current ROS2 design keeps the workspace small and beginner-friendly:

- `bridge_interfaces` defines the raw firmware and bridge-facing ROS interfaces
- `bridge` wraps the shared `nuevo_bridge` runtime and exposes ROS topics and services
- `robot` is the main robot application package
- `sensors` is for Raspberry Pi connected sensors outside the Arduino firmware
- `vision` is for camera and perception code

For your first session, [watch one ROS 2 topic](../docs/getting-started/robot.md) or [try the laptop demonstration](../docs/getting-started/laptop.md). For package design, read the [node map](../docs/ros2/ros2_nodes_design.md) and [bridge architecture](../docs/ros2/bridge_runtime.md).

## Package Layout

```text
ros2_ws/
├── src/
│   ├── bridge_interfaces/   # raw bridge-facing ROS interfaces that mirror the current protocol
│   ├── bridge/              # ROS wrapper around the shared nuevo_bridge runtime
│   ├── robot/               # main robot logic, bringup, config, URDF, RViz
│   ├── sensors/             # Pi-side sensor nodes outside the Arduino firmware
│   └── vision/              # camera and perception nodes
├── docker/                  # Docker image, compose files, and entrypoint scripts
└── README.md
```

Workspace-level ROS2 docs now live in:

```text
docs/ros2/
```


## Shared Runtime Model

The ROS bridge does not duplicate the web bridge.

- The shared Python runtime lives in [nuevo_ui/backend/nuevo_bridge](../nuevo_ui/backend/nuevo_bridge)
- The ROS package lives in [src/bridge](src/bridge)
- In ROS mode, one integrated `bridge` process owns:
  - one serial connection to the Arduino
  - one decode path
  - one FastAPI/WebSocket UI server
  - one ROS node

That means the UI and ROS always see the same decoded firmware state and use the
same outbound command path.


## Raw ROS API

The raw ROS topics use the same lowercase snake_case names as the bridge and
firmware protocol. Examples:

- `/sys_state`
- `/sys_power`
- `/dc_state_all`
- `/step_state_all`
- `/sensor_imu`
- `/sensor_kinematics`
- `/dc_set_velocity`
- `/dc_home`
- `/sensor_mag_cal_cmd`

This workspace intentionally treats those raw topics as the primary internal ROS
API. Standard ROS topics such as `/odom` or `/imu/data` can be added later as
adapters if needed.

See [docs/reference/COMMUNICATION_PROTOCOL.md](../docs/reference/COMMUNICATION_PROTOCOL.md) for the
protocol naming and semantics that these topics mirror.


## Command API Rule

Use the ROS API based on how the command behaves:

- use services for discrete actions where the caller expects success, rejection, or timeout
- use topics for continuous setpoints or frequently updated control inputs

Current example:

- `/set_firmware_state` uses `bridge_interfaces/srv/SetFirmwareState`
- `/dc_set_velocity` uses `bridge_interfaces/msg/DCSetVelocity`
- `/dc_set_pwm` uses `bridge_interfaces/msg/DCSetPwm`

The raw `/sys_cmd` topic still exists for low-level debugging, but normal ROS
callers should prefer `/set_firmware_state`.


## Workflow Overview

Docker is the default workflow for ROS2 because ROS2 Jazzy officially targets
Ubuntu 24.04, while the project may be developed on Raspberry Pi OS / Ubuntu,
macOS, or Windows.

Choose one robot runtime. The optional Jetson positioning service is covered in the [Docker guide](docker/README.md).

| Platform | Compose file | Mode |
|---|---|---|
| Raspberry Pi with Arduino | `ros2_ws/docker/docker-compose.rpi.yml` | real hardware |
| macOS / Windows | `ros2_ws/docker/docker-compose.vm.yml` | mock bridge |

Important:

- `docker compose build` rebuilds the Docker image layers
- the container entrypoint runs `colcon build` each time the container starts
- `/ros2_ws/build` and `/ros2_ws/install` are cached in named Docker volumes
- Pi Compose starts the bridge automatically. VM Compose requires a manual bridge launch.


## First-Time Setup

### 1. Choose the Compose File

From the repository root:

#### Raspberry Pi

```bash
COMPOSE=ros2_ws/docker/docker-compose.rpi.yml
```

#### macOS / Windows

```bash
COMPOSE=ros2_ws/docker/docker-compose.vm.yml
```


### 2. Raspberry Pi UART Setup

If you are using a real Raspberry Pi 5 with the Arduino bridge, enable UART
first. A shorter reference is also in
[`docs/ros2/rpi_setup.md`](../docs/ros2/rpi_setup.md).

```bash
sudo nano /boot/firmware/config.txt
```

Make sure it contains:

```text
enable_uart=1
dtoverlay=uart0-pi5
```

Then remove any serial-console entry from:

```bash
sudo nano /boot/firmware/cmdline.txt
```

Examples to remove:

```text
console=serial0,115200
console=ttyAMA0,115200
```

Reboot and verify:

```bash
ls -l /dev/ttyAMA0
```

The current bridge runtime expects:

```text
/dev/ttyAMA0 @ 200000 baud
```


### 3. Raspberry Pi Camera Setup

If the Pi CSI camera is used, install the native Ubuntu camera service before
starting the ROS2 container:

```bash
./ros2_ws/host_camera/install.sh
```

The installer creates a host-managed v4l2loopback camera at:

```text
/dev/video10
```

The ROS2 container mounts that virtual camera as a regular V4L2 device. Students
should not need to install or debug `libcamera` inside Docker.


### 4. Build the Frontend Once

On the Raspberry Pi, `sudo ./ros2_ws/setup_rpi.sh` now builds the frontend and
copies it into `nuevo_ui/backend/static/` automatically.

If you need to rebuild the UI manually after frontend changes, run:

```bash
cd nuevo_ui/frontend
npm ci
npm run build
cd ../..
cp -r nuevo_ui/frontend/dist/. nuevo_ui/backend/static/
```


### 5. Start the Container

From the repository root:

```bash
docker compose -f $COMPOSE build
docker compose -f $COMPOSE up -d
docker compose -f $COMPOSE logs -f ros2_runtime
```

Wait until the log shows that `colcon build` finished and the container is
ready.


### 6. Camera Sanity Check

If the Pi CSI camera is used, run this from the Raspberry Pi host after the ROS2
container is running:

```bash
./ros2_ws/host_camera/check.sh
```

The check captures one frame on the host and one frame from inside the Docker
container:

```text
/tmp/nuevo_camera_check/host_loopback.jpg
/tmp/nuevo_camera_check/docker_loopback.jpg
```


### 7. Enter the Running Container

Use the helper script:

```bash
./ros2_ws/docker/enter_ros2.sh        # default: rpi
./ros2_ws/docker/enter_ros2.sh rpi    # real hardware compose file
./ros2_ws/docker/enter_ros2.sh vm     # mock compose file
COMPOSE=ros2_ws/docker/docker-compose.rpi.yml ./ros2_ws/docker/enter_ros2.sh
./ros2_ws/docker/enter_ros2.sh --help
```

The helper:

- selects the compose file
- runs `docker compose exec`
- sources `/opt/ros/jazzy/setup.bash`
- sources `/ros2_ws/install/setup.bash`
- drops you into `/ros2_ws`

Manual fallback:

```bash
docker compose -f $COMPOSE exec ros2_runtime bash
source /opt/ros/jazzy/setup.bash
source /ros2_ws/install/setup.bash
cd /ros2_ws
```


### 8. Sanity Check the Workspace

Inside the container:

```bash
ros2 pkg list | grep -E 'bridge_interfaces|bridge|robot|sensors|vision'
ros2 interface show bridge_interfaces/msg/SystemPower
ros2 interface show bridge_interfaces/msg/DCStateAll
ros2 interface show bridge_interfaces/srv/SetFirmwareState
```

Expected result:

- all five package names appear
- the message and service definitions print correctly


### 9. Check the bridge

The **Pi** runtime already starts the bridge. In a container shell, use `ros2 node list` to confirm that `/bridge` appears once. [Read uptime](../docs/getting-started/robot.md) to check that real data is arriving.

For **VM development** only, run `ros2 run bridge bridge` inside the VM container if the bridge is absent. Leave that shell running. Open a second VM shell to inspect topics.

### 10. Choose additional nodes

The [robot node](src/robot/README.md) loads [main.py](src/robot/robot/main.py). The included program enters RUNNING and attempts to navigate immediately. Read it before starting the node and follow the [instructor checklist](../docs/guides/instructors.md) before motion. Start sensors and vision only when needed.

## Daily Workflow

### Re-enter the Container

```bash
./ros2_ws/docker/enter_ros2.sh rpi
```

or:

```bash
./ros2_ws/docker/enter_ros2.sh vm
```

This is the normal way to get back into `/ros2_ws` with ROS sourced correctly.


### Restart a Node After Code Changes

Stop foreground nodes with Ctrl+C once the robot is safely stationary. For the Pi's managed bridge, restart the runtime from the Pi host with `./ros2_ws/docker/restart.sh rpi`. Do not launch a second bridge inside the running Pi container.

## Do I Need `colcon build` After Updates?

Not always.

### Usually no rebuild needed

If you changed only Python source and the workspace was built with
`--symlink-install`, restarting the affected node is usually enough.

Typical examples:

- `ros2_ws/src/bridge/bridge/*.py`
- `ros2_ws/src/robot/robot/*.py`


### Rebuild required

You should rebuild the ROS workspace when you change:

- `.msg` or `.srv` files
- `package.xml`
- `CMakeLists.txt`
- package entry points or install metadata
- anything that generates code or alters the install tree

Examples:

- adding a new message in `bridge_interfaces/msg`
- changing `bridge_interfaces/CMakeLists.txt`
- seeing import errors for a new message that exists in `src/` but not in `install/`


### Safe rule of thumb

- Python-only change: try restarting the node first
- message/service/build-file change: rebuild
- if the running behavior still looks old: rebuild anyway


## Rebuild and Rerun the Entrypoint

### Rerun the entrypoint and reuse the cached ROS build

Use this after normal source edits when the Docker image itself did not change.

```bash
docker compose -f $COMPOSE restart ros2_runtime
docker compose -f $COMPOSE logs -f ros2_runtime
```

This restarts the container, reruns `/entrypoint.sh`, and runs `colcon build`
again against the existing cached `build/` and `install/` volumes.


### Rebuild the Image and Then Rerun the Entrypoint

Use this after Dockerfile, apt, pip, or system dependency changes.

```bash
docker compose -f $COMPOSE build ros2_runtime
docker compose -f $COMPOSE up -d --force-recreate ros2_runtime
docker compose -f $COMPOSE logs -f ros2_runtime
```


### Troubleshooting stale builds

Check the [Docker guide](docker/README.md) and [runtime logs](../docs/guides/operation.md). Avoid `down -v` for routine builds. It removes the user-account volume along with the build cache.

## Firmware state and topic checks

[Read a status message](../docs/getting-started/robot.md) first. The [integration test guide](../docs/ros2/integration_test.md) separates read-only checks from commands that can move hardware.

## Native Ubuntu 24.04 Workflow

Stop any competing bridge before using the serial device. Native ROS2 is optional. If you are on Ubuntu 24.04, you can build the
workspace without Docker after installing ROS2 Jazzy.

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

The shared backend source must also be available on `PYTHONPATH` or pointed to
with `NUEVO_BRIDGE_SOURCE`:

```bash
export NUEVO_BRIDGE_SOURCE="$(pwd)/../nuevo_ui/backend"
ros2 run bridge bridge
```


## Beginner Notes

- `bridge_interfaces` is the raw firmware and bridge-facing interface package. It is not a node.
- `bridge` is the ROS package that starts the integrated UI + ROS bridge.
- `nuevo_bridge` is the shared Python runtime outside `ros2_ws`.
- `robot` is the main student application layer. It wraps the bridge API and is where FSM logic lives.
- `sensors` and `vision` handle Pi peripherals and camera processing.
- discrete operations such as firmware state changes should use services
- continuous commands such as velocity or PWM should stay on topics
