# MuJoCo navigation simulator

Use this setup to test robot motion and LiDAR navigation on a Linux desktop with Docker Compose and an X11 or XWayland session. The model simulates kinematics only. The [default laptop simulator](../../docs/getting-started/laptop.md) works without a graphical display.

## Start

Use a Git clone of Project NUEVO. The ZIP download omits the simulator submodule. Run these commands from the repository root in a desktop terminal. Stop the default laptop simulator first with `docker compose stop` if it is using port 8000. The viewer uses your session's `DISPLAY` and `XAUTHORITY` (default `~/.Xauthority`).

```sh
git submodule update --init -- ros2_ws/src/mujoco_nuevo_bridge
./ros2_ws/docker/enter_ros2.sh --build sim
```

Docker starts the ROS bridge and [dashboard](http://127.0.0.1:8000/). In the container, start the viewer.

```sh
ros2 run mujoco_nuevo_bridge mujoco_nuevo_bridge
```

Use `--ros-args -p env:=env_obs_corridor.xml` for the obstacle corridor. The [simulator package](../../ros2_ws/src/mujoco_nuevo_bridge/) supplies the robot, scenes and simulated firmware. Its models directory is writable for generating new XML files.

## Check and stop

Open another host terminal with `./ros2_ws/docker/enter_ros2.sh sim`. Run `ros2 topic echo /scan --once` inside it to check LiDAR. The dashboard should show **Simulation** and advancing uptime.

Close the viewer, exit the shells and stop the service from the host.

```sh
docker compose -f ros2_ws/docker/docker-compose.sim.yml stop
```
