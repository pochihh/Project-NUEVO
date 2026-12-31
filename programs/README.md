# Write your first program

1. Start the [laptop simulator](../docs/getting-started/laptop.md) and open its ROS 2 shell.
2. Run `ros2 run robot robot`. The supplied [main.py](main.py) prints controller uptime once a second. Press **Ctrl+C** to stop.
3. Edit the file on your computer. Try printing `robot.system.state` too. Save and rerun the command in the container. Program edits take effect on each run.
4. Run an [example](examples/README.md) by name, keeping your own program intact.

```sh
ros2 run robot robot --ros-args -p program:=examples/01_hello_robot.py
```

Each file defines `run(robot)`. ROS callbacks keep receiving data as your function runs. Use `robot.sleep(seconds)` for pauses and `robot.ok()` in loops. The node waits up to five seconds for the first controller status and reports missing or stale data. Only run Python files you trust.

Your program decides what to do next. For a sequence of actions, write them in order. For a mission that reacts to events, use a local `state` variable as in [example 06](examples/06_state_machine.py). The controller tracks its own operating state, such as `IDLE` or `RUNNING`, which you can read through `robot.system.state`.

**Motion is explicit.** Review the [robot profile](../robots/README.md) and [hardware checks](../docs/guides/instructors.md#introduce-motion-deliberately) first. Run one controlling program at a time. Calling `robot.system.start()` requests RUNNING even in examples that only use buttons. After a start request, the node stops and disables the drive and sends STOP on return, interruption or exception. It never resets a fault. Verify the controller has stopped. Keep the physical disconnect available in case of lost communication.

## Diagnostics

The existing ROS commands `ros2 run robot orientation_fusion_demo`, `ros2 run robot position_fusion_demo` and `ros2 run robot new_example` run [diagnostic programs](diagnostics/) through the same API. **All three command motion.** The first spins 180°, the second drives up to 3 m and the third steers toward (1000, 0) mm using LiDAR. For fusion comparisons enable the relevant sensor in the profile and verify its data before starting.

[Student API](../docs/reference/robot-api.md) · [Examples](examples/README.md) · [Robot settings](../robots/README.md)
