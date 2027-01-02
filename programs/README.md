# Write your first program

[Your first ROS 2 program](../docs/tutorials/05-first-ros2-program.md) · [Robot API](../docs/reference/robot-api.md) · [Examples](examples/README.md) · [Robot settings](../robots/README.md) · [All documentation](../docs/README.md)

1. Start the [laptop simulator](../docs/getting-started/laptop.md) and open its ROS 2 shell. On a prepared Pi, use [Terminal 1 for sensors and Terminal 2 for the program](../docs/guides/operation.md#develop-with-two-terminals).
2. Run `ros2 run robot robot`. The supplied [main.py](main.py) prints controller uptime once a second. Press **Ctrl+C** to stop.
3. Edit `programs/main.py` on the Pi with [VS Code Remote - SSH](../docs/guides/linux.md#edit-a-file), or on your laptop for simulation. Try printing `robot.system.state` too. Save and rerun the command in the same container terminal.
4. Run an [example](examples/README.md) by name, keeping your own program intact.

```sh
ros2 run robot robot --ros-args -p program:=examples/01_hello_robot.py
```

Each file defines `run(robot)`. ROS callbacks keep receiving data as your function runs. Use `robot.sleep(seconds)` for pauses and `robot.ok()` in loops. The node waits up to five seconds for the first controller status and reports missing or stale data. Only run Python files you trust.

Your program decides what to do next. For a sequence of actions, write them in order. For a mission that reacts to events, [sketch a statechart](../docs/guides/statecharts/README.md) and use a local `state` variable as in [example 06](examples/06_state_machine.py). The controller tracks its own operating state, such as `IDLE` or `RUNNING`, which you can read through `robot.system.state`.

**Motion is explicit.** Review the [robot profile](../robots/README.md) and [hardware checks](../docs/guides/instructors.md#introduce-motion-deliberately) first. Run one controlling program at a time. Calling `robot.system.start()` requests RUNNING even in examples that only use buttons. The program decides when to call it. Compare [example 08](examples/08_odometry.py), which waits for a tap before calling `drive.move()`, with [example 09](examples/09_path_following.py), which reads the buttons on each pass through its own steering loop. After a start request, the node stops and disables the drive and sends STOP on return, interruption or exception. It never resets a fault. Verify the controller has stopped. Keep the physical disconnect available in case of lost communication.

## Diagnostics

Use the same runner with a file under [diagnostics/](diagnostics/). **All three programs command motion.** Check clearance, enable the relevant sensors and verify fresh data first. For example, the orientation test spins 180°.

```sh
ros2 run robot robot --ros-args -p program:=diagnostics/orientation_fusion_demo.py
```

The [position test](diagnostics/position_fusion_demo.py) drives up to 3 m. The [potential field test](diagnostics/apf_navigation.py) steers toward (1000, 0) mm using LiDAR. Substitute their relative paths for the program above.
