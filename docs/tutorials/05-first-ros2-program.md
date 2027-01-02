# Tutorial 5. Your first ROS 2 program — Make the robot say hello

[All tutorials](../../README.md#tutorials) · [Previous tutorial](04-dashboard.md) · [Linux and VS Code](../guides/linux.md) · [Robot API](../reference/robot-api.md)

**Goal** — Hold button 1 on the board and see `Hello, robot!` on your laptop. Release it and see `Waiting`. The wheels stay still.

Keep actuator power isolated. Open the dashboard from [Tutorial 4](04-dashboard.md) and check that the Mega is in **IDLE** and **Uptime** is counting up. Leave **Start** alone.

## 1. Find out where your program runs

When you press a button, the **Mega** reads it. The **bridge** on the Pi passes that reading to the dashboard and to ROS 2. Your program can listen to the same reading and decide how to respond.

| Where you work | What you do there |
| --- | --- |
| Laptop browser | Watch the dashboard. |
| VS Code editor | [Open the project on the Pi](../guides/linux.md#find-the-project) and edit files in that window. |
| Pi terminal | Choose **Terminal → New Terminal** in the connected window. Run setup commands here. |
| Inside Docker on the Pi | Run ROS 2 commands. A container is the environment that holds the bridge and the tools your program uses. |

In VS Code, check that the lower-left corner shows **SSH** and your Pi's name or address. Open **programs → main.py** in Explorer. In the [starter](../../programs/main.py), look for `print` and `robot.sleep(1)`. Predict how often it prints. If the file already contains motion commands, stop here and review it with the operator.

## 2. Listen to the robot

**Pi terminal** · Open one terminal in VS Code at the project root. Run each line and press **Enter**. The first command enters Docker and the second prints your current folder.

```sh
./ros2_ws/docker/enter_ros2.sh rpi
pwd
```

Expect `/ros2_ws`. You're now **inside Docker**. Run these two commands.

```sh
ros2 node list
ros2 topic list
```

A **node** is a running ROS 2 program. Find `/bridge` in the first list. A **topic** is a named stream of messages. Find `/sys_state` for controller status and `/io_input_state` for the buttons and switches in the second list.

Listen to just the clock field in the status messages.

```sh
ros2 topic echo /sys_state bridge_interfaces/msg/SystemState --field uptime_ms
```

`echo` displays incoming readings. `bridge_interfaces/msg/SystemState` tells ROS 2 how to read the message. `--field uptime_ms` selects one number. For example, `12000` means 12 seconds. Compare it with **Uptime** on the dashboard. Press **Ctrl+C** to stop listening. The dashboard clock keeps going.

## 3. Run your first ROS 2 program

**Inside Docker** · Run the starter.

```sh
ros2 run robot robot
```

The first `robot` names a package, a collection of ROS 2 tools. The second names the program launcher in that package. It opens `programs/main.py` and calls the function named `run` with a `robot` object. That's how your code gets the latest readings.

Expect output like this, about one line per second.

```text
Uptime 12000 ms
Uptime 13000 ms
Uptime 14000 ms
```

Press **Ctrl+C** in the terminal. You've stopped your program. The bridge is still running. Leave this terminal inside Docker.

## 4. Make button 1 say hello

1. Edit `programs/main.py`. Replace just the `print(...)` line with the `if` and `else` block below. Here's the complete file.

   ```python
   from robot import Robot


   def run(robot: Robot):
       while robot.ok():
           if robot.buttons.pressed(1):
               print("Hello, robot!", flush=True)
           else:
               print("Waiting", flush=True)
           robot.sleep(1)
   ```

2. Check that `if`, `else` and `robot.sleep(1)` line up. [Save the file](../guides/linux.md#edit-a-file).
3. Click the same **Docker terminal** and run `ros2 run robot robot` again. Docker reads the file you just saved on the Pi.
4. Hold [button 1](02-arduino.md#2-check-buttons-limits-and-voltages) for two seconds, then release it. Check the dashboard and terminal. Expect `Waiting`, then `Hello, robot!`, then `Waiting` again. A quick tap can fall between readings.
5. Press **Ctrl+C** in the terminal. Change `robot.sleep(1)` to `robot.sleep(0.2)`, save and rerun the same command. Which version catches a shorter press? Press **Ctrl+C** when you're done.

You just used the **Robot API**, the set of commands you can call from `main.py`. The `while` loop repeats while the controller is healthy. Each time around, `if` checks the latest button value from `/io_input_state`. The `else` branch runs when the button is up. `robot.sleep(1)` pauses for one second before checking again.

## 5. Run an example without changing your file

**Inside Docker**, try the [hello example](../../programs/examples/01_hello_robot.py).

```sh
ros2 run robot robot --ros-args -p program:=examples/01_hello_robot.py
```

Everything after `--ros-args` selects another file for this run. It prints five status readings and exits. Run `ros2 run robot robot` again and your button program returns. Press **Ctrl+C**, then type `exit` once.

| If you're stuck | Try this |
| --- | --- |
| `ros2: command not found` | Check `pwd`. Enter Docker from the project folder on the Pi. |
| No `/bridge` or no clock readings | Repeat the [bridge and connection checks](04-dashboard.md#2-start-the-bridge-manually). |
| The old program still runs | Check the **SSH** indicator, save `programs/main.py` on the Pi, then stop and rerun the program. |
| `IndentationError` | Match the spaces in the complete example. Use spaces consistently. |
| The button never changes the text | Hold button 1 until two lines print. Check the same button on the dashboard and verify which file the launcher prints at startup. |

**Ready to continue** — You can change a live response and rerun it while the Mega stays in **IDLE**. To keep your work, [save it to your fork](../guides/git.md#save-a-change-to-github).

For more practice, explore [how containers work](https://docs.docker.com/learn/content/what-is-a-container/), [how ROS 2 topics carry messages](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Topics/Understanding-ROS2-Topics.rst) or [what else the robot can read](../reference/robot-api.md#position-and-sensing).

[Next tutorial · Fit and check the wheels](06-wheels.md) · [End the session](../guides/operation.md#end-a-session)
