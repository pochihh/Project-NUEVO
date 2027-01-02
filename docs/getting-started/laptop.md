# Try NUEVO on a laptop

[All guides](../README.md) · [Have a robot already?](robot.md)

**First goal** · Watch the same clock tick in a browser and in ROS 2. A simulated Arduino supplies the readings. Leave all robot hardware disconnected.

## 1. Prepare the laptop

1. Install and start [Docker Desktop](https://docs.docker.com/get-started/get-docker/) or use Docker Engine with the Compose plugin on Linux. Docker runs NUEVO and its tools together in a **container**. Python, Node.js and ROS 2 are included in the build.
2. [Fork NUEVO and clone your fork](../guides/git.md) to keep your work. For a temporary test, you can also extract the project ZIP. Open the [simulation folder](../../simulation/) inside the project. It contains `compose.yaml` and the `mujoco` folder.
3. Open a terminal there. On Windows, right-click in the folder and choose **Open in Terminal**. On macOS or Linux you can type `cd` followed by a space, drag the folder into Terminal and press Enter. Run each command below by pasting it and pressing Enter.

**Laptop terminal** · Check that Compose prints a version and Docker lists its containers. An empty list with column headings is fine.

```sh
docker compose version
docker ps
```

## 2. Start the simulator

**Laptop terminal** · Run this command from `simulation/`. If you opened a terminal at the project root, run `cd simulation` first.

```sh
docker compose up --build --wait
```

The first build needs internet access and can take several minutes. Docker builds the dashboard, installs ROS 2 Jazzy and starts the **bridge**, the program that shares readings with the browser and ROS 2. Wait for the command to finish successfully. The simulator keeps running in the background.

## 3. Find the clock

**Browser** · Open [the dashboard](http://127.0.0.1:8000/). The address `127.0.0.1` means this laptop.

1. On a fresh local installation, sign in as `user` with password `162`. For an existing installation, use the account your instructor provided.
2. Check for **Simulation** under **NUEVO UI**. In **Arduino**, look for **IDLE**. Leave the controls alone.
3. Record **Uptime**, wait five seconds, then read it again. Refresh the page. The counter should keep advancing because the simulated controller runs in Docker.

## 4. Read the same clock in ROS 2

**Laptop terminal** · Open a command prompt inside the running container.

```sh
docker compose exec ros2_runtime bash
```

**Inside Docker** · The prompt changes. List the programs, called **nodes**, then listen to a named stream of messages, called a [topic](../../ros2_ws/README.md).

```sh
ros2 node list
ros2 topic echo /sys_state bridge_interfaces/msg/SystemState --field uptime_ms
```

Expect one `/bridge` and one `/mock_lidar`. You can also expand **ROS Nodes** in the dashboard to find them. The bridge publishes `/sys_state`. The second command subscribes to it and prints only `uptime_ms`, the clock in milliseconds. For example, `12000` means 12 seconds. Compare two readings with the browser. They should advance at the same rate.

Press **Ctrl+C** to stop listening.

## 5. Read uptime in Python

**Inside Docker** · Run the [starter program](../../programs/main.py).

```sh
ros2 run robot robot
```

It prints uptime every second and leaves the controller in IDLE. In a second container shell, run `ros2 node info /robot` and find `/sys_state` under subscriptions. Press **Ctrl+C** in the first shell to stop the program.

Edit `programs/main.py` on your laptop and rerun the command. To try a separate [example](../../programs/examples/README.md) that finishes after five readings, run

```sh
ros2 run robot robot --ros-args -p program:=examples/01_hello_robot.py
```

### Try the drive buttons

Use two shells in the **laptop simulator**. In the first, run the [odometry example](../../programs/examples/08_odometry.py).

```sh
ros2 run robot robot --ros-args -p program:=examples/08_odometry.py
```

Wait for **IDLE**. In the second shell, simulate a tap of button 1. The mock releases it automatically after 0.3 seconds.

```sh
ros2 topic pub --once /mock/button_tap bridge_interfaces/msg/IOInputState '{button_mask: 1}'
```

After the countdown, expect a 200 mm virtual drive. To interrupt this blocking drive, press **Ctrl+C** in the first shell.

To practise cancelling a path with a button, launch [example 09](../../programs/examples/09_path_following.py) in the first shell.

```sh
ros2 run robot robot --ros-args -p program:=examples/09_path_following.py
```

Send the same start tap from the second shell. After `MOVING`, repeat the tap command with `button_mask: 2`. Expect `Cancelled by button 2.` Only the laptop mock listens to this topic. The other simulated buttons continue to change randomly.

Type `exit` in each shell to return to the laptop. The dashboard stays available.

## 6. Stop and come back

**Laptop terminal** · Stop the simulator when you finish.

```sh
docker compose stop
```

Next time use `docker compose up --wait` in `simulation/`. The simulated clock starts over and your account stays saved. After downloading project updates, repeat the build command in step 2.

## If something goes wrong

| What you see | What to do |
| --- | --- |
| Docker cannot connect | Start Docker, wait until it is ready, then retry `docker ps`. |
| No configuration file or unsupported `include` | Check that `compose.yaml` is in the current folder. Update [Compose](https://docs.docker.com/reference/compose-file/include/) if it cannot read the file. |
| Port 8000 already in use | Check `docker ps` for an existing session. Stop your previous demo before restarting. Ask the owner before stopping a shared service. |
| Startup fails or the page stays blank | In the laptop terminal run `docker compose ps -a` and `docker compose logs --tail 60`. Check [the health page](http://127.0.0.1:8000/health) for both `"mock_mode": true` and `"ros2_mode": true`. |
| `ros2` command missing | Repeat the `docker compose exec` step. ROS 2 commands run inside the container. |
| No readings | Wait a few seconds, repeat `ros2 node list` and check [troubleshooting](../ros2/troubleshooting.md). Avoid starting another bridge. |

**Next** · [Write your own program](../../programs/README.md), [trace the clock through the system](../reference/architecture.md) or [connect to an assembled robot](robot.md). For web development only, there is a [standalone demo](../../nuevo_ui/README.md#standalone-laptop-demo).
