# Tutorial 7. Drive to a tape mark and turn

[All tutorials](../../README.md#tutorials) · [Previous tutorial](06-wheels.md) · [Drive commands](../reference/robot-api.md#motion)

**Goal** — Drive 200 mm, compare the robot's estimate with a ruler, then make a left turn. Start only after both wheels passed the [raised-wheel check](06-wheels.md#5-make-both-wheels-agree).

## 1. Mark the starting position

On a clear, level floor, lay two short strips of tape 200 mm apart. With drive power off, line up the **axle midpoint** over the first strip. Point the nose straight toward the second. Leave room to overshoot and turn.

The robot estimates its movement from wheel rotations. This is called **odometry**. A **pose** records where the axle midpoint is and which way the robot faces.

<p align="center">
  <img src="../images/robot-pose.png" width="380" alt="A blue dot marks the robot position on a fixed floor grid. An arrow shows its heading measured counterclockwise from positive X.">
</p>

Read the picture as a map of the floor. **X** points right, **Y** points up and **θ** is the heading. In the Robot API, positions use millimetres and headings use degrees.

When you call `robot.odometry.reset()`, the current axle midpoint becomes `(0, 0)` and the current forward direction becomes **+Y**, or 90°. Reset changes the estimate. The robot stays where it is.

## 2. Prepare for each floor run

1. Use one operator and a supervisor. Keep people, cables, loose objects and drop-offs out of the entire route, including the space swept by the body when turning. Locate the physical drive-power disconnect. Keep the arm and other actuators unpowered.
2. Check [the dashboard](04-dashboard.md#3-check-live-data) for fresh readings and **IDLE**. Close any other motion program. Leave the dashboard's **Start** button alone. The examples request **RUNNING** themselves.
3. If you already have a Docker shell from Tutorial 6, keep it. Otherwise open a **Pi terminal** and enter Docker.

   ```sh
   cd ~/Project-NUEVO
   ./ros2_ws/docker/enter_ros2.sh rpi
   ```

4. Review the command before enabling drive power. Release both buttons. For each run, launch the example, wait for **IDLE**, then press and release **button 1** once within the time shown (30 seconds for examples 07–10 and 10 seconds for example 13). Step clear during the two-second pause. The program starts the controller and runs once. A held button or a timeout requires a fresh launch.
5. The terminal operator uses **Ctrl+C** to interrupt motion. Button 2 can cancel startup during the pause. Once `move()` or `turn()` begins, your program waits inside that call and cannot check the buttons. If motion is unexpected or the robot fails to stop, use the physical disconnect immediately. After each run confirm the wheels stopped, isolate drive power and check for **IDLE** before approaching.

## 3. Drive 200 mm

Read [example 08](../../programs/examples/08_odometry.py). After startup it resets the pose, prints it, calls `robot.drive.move(200)` and prints the new pose. The command waits for the move to finish. It has no obstacle detection.

Follow Step 2. **Inside Docker**, run once.

```sh
ros2 run robot robot --ros-args -p program:=examples/08_odometry.py
```

| When | Robot estimate | Physical check after isolating power |
| --- | --- | --- |
| Start | Near `(0, 0, 90°)` | Axle over the first mark |
| Finish | Near `(0, 200, 90°)` | Axle near the second mark, nose still pointing forward |

Measure from the first mark to the axle, using the same reference point at both ends. The controller begins stopping within 10 mm of the target in its estimate. Tire slip and coasting can change the actual distance. Record both numbers. Repeat from the same mark to see whether the error repeats.

## 4. Add a left turn

[Example 07](../../programs/examples/07_differential_drive.py) calls `robot.drive.move(300)` followed by `robot.drive.turn(90)`. Make a new mark **300 mm** ahead and a perpendicular line pointing left. Check the full turning clearance.

Repeat Step 2 and run **inside Docker**.

```sh
ros2 run robot robot --ros-args -p program:=examples/07_differential_drive.py
```

Expect a straight drive followed by a quarter turn to the robot's left. This example keeps the previous pose. Judge the **change** in heading against the tape. A negative turn goes right. A negative distance drives backward.

## 5. Diagnose a mismatch

| What you observe | What to check first |
| --- | --- |
| Spins when asked to go straight | Isolate power. Repeat the [wheel checks](06-wheels.md#4-test-one-motor-at-a-time) and verify left, right and `inverted`. |
| Veers to one side | Check for a loose hub, mismatched tires, drag or slipping. |
| Travels consistently too far or too little | Remeasure the outside diameter. Roll the wheel one full turn and divide the distance by π to check its effective diameter. |
| Drives straight accurately but turns too far or too little | Remeasure the distance between tread centres. Check tire scrub on the test surface. |
| Times out or reports stale data | Isolate drive power. Verify encoder readings and [bridge health](../ros2/troubleshooting.md) before retrying. |

Change one thing at a time. After a dimension change, [reload the profile](06-wheels.md#3-enter-the-measurements) and repeat the raised-wheel check before another floor run.

**Ready to continue** — You can predict the direction of a command and compare the printed pose with the actual floor position.

[Next tutorial · Give the robot a memory](08-state-machines.md) · [End the session](../guides/operation.md#end-a-session)
