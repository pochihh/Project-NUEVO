# Generate a student state machine

Write the requested file under `programs/`. Use `programs/main.py` when replacing the starter is intended. Follow the [component API](../../reference/robot-api.md) and [state machine example](../../../programs/examples/06_state_machine.py).

- Define `run(robot)`. The ROS node owns startup, subscriptions and shutdown. Use the shared robot profile for hardware settings.
- Follow the initial state and each labeled transition. Put one-time actions on entry, evaluate guards in the current state and run exit actions before changing state. Return at the final state.
- Use `robot.buttons.was_pressed(1)` for an edge or `robot.buttons.pressed(1)` for a held button. Read limit switches with `robot.limits.triggered(1)` or `robot.limits.was_triggered(1)`. Pace the loop with `robot.sleep(0.05)`.
- Leave observation-only programs passive. For an explicitly authorized motion design, call `robot.system.start()` before actuator commands. Never reset faults automatically. Disable individual motors and servos in `finally`.
- Distance moves, turns and navigation calls block. Use `robot.drive.set_velocity()` and `robot.drive.stop()` for continuous control. A polling loop cannot check a button during a blocking move. Flag diagrams requiring concurrent cancellation for review. Preserve timeouts and report missing hardware assignments or ambiguous transitions.

Test the selected program in simulation first, using `ros2 run robot robot --ros-args -p program:=my_mission.py` for a file named `programs/my_mission.py`.
