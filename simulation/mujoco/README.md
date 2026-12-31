# MuJoCo navigation simulator

Use this setup to test robot motion and LiDAR navigation on a Linux desktop with Docker Compose and an X11 or XWayland session. The model simulates kinematics only. The [default laptop simulator](../../docs/getting-started/laptop.md) works without a graphical display.

## Start

The bridge and models are included in both Git clones and ZIP downloads. Run the host commands from the project root in a desktop terminal. If the default laptop simulator is using port 8000, stop it with `docker compose -f simulation/compose.yaml stop`. The viewer uses your session's `DISPLAY` and `XAUTHORITY` (default `~/.Xauthority`).

```sh
./ros2_ws/docker/enter_ros2.sh --build sim
```

Docker starts the ROS bridge and [dashboard](http://127.0.0.1:8000/). In the container, start the viewer.

```sh
ros2 run mujoco_nuevo_bridge mujoco_nuevo_bridge
```

Append `--ros-args -p env:=env_obs_corridor.xml` for the obstacle corridor. Docker mounts this package at `/ros2_ws/src/mujoco_nuevo_bridge`. The [models directory](mujoco_nuevo_bridge/models/) is writable so generated scenes persist on the host.

## Robot and programs

By default the bridge builds its model in memory from the [same profile](../../robots/README.md) as the Pi and laptop simulator. It uses chassis size, wheel diameter and spacing, motor channels and signs, LiDAR placement and range. No XML regeneration is needed. An explicit `-p robot:=robot.xml` selects a fixed model instead. Keep its geometry consistent with the active profile.

With the viewer running, open a second container shell and run `ros2 run robot robot` to read uptime. Try the [student examples](../../programs/examples/README.md) with the number keys 1–9 and 0 for buttons 1–10. This simulation moves the base kinematically and does not enforce collision stops.

## Check and stop

Open another host terminal with `./ros2_ws/docker/enter_ros2.sh sim`. Run `ros2 topic echo /scan --once` inside it to check LiDAR. The dashboard should show **Simulation** and advancing uptime.

Close the viewer, exit the shells and stop the service from the host.

```sh
docker compose -f ros2_ws/docker/docker-compose.sim.yml stop
```

## Source

This package includes Jacob Chun's [MuJoCo–NUEVO bridge at cb82cc9](https://github.com/jkep-chun/mujoco_nuevo_bridge/tree/cb82cc953f942e099fbd2d6ea0bc870ef5bb85a5). The [package manifest](package.xml) declares the [MIT license](LICENSE). The local version adds profile-based model generation and student program support. Updates from upstream are imported manually.
