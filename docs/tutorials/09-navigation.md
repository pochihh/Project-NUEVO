# Tutorial 9. Follow a route and navigate with LiDAR

[All tutorials](../../README.md#tutorials) · [Previous tutorial](08-state-machines.md) · [Coordinate guide](../reference/coordinates.md)

**Goal** — Mark a route on the floor, predict which way the robot will steer and watch it follow the route. If you have a LiDAR scanner, try giving the robot a destination instead.

## 1. Draw the route before running it

A **waypoint** is a position along a route. [Example 09](../../programs/examples/09_path_following.py) uses four. It resets the robot's position, so stand behind the start with the nose facing forward. For this first run leave optional positioning corrections off.

Mark each point from the **same start**. Use the axle midpoint as your reference.

![Floor map in millimetres. From the origin, mark 0, 300 straight ahead, then 150, 450 diagonally to the right and 350, 450 farther right. Positive X points right and positive Y points forward.](../images/route-waypoints.png)

| Point `(x, y)` in mm | Put a tape mark here |
| --- | --- |
| `(0, 0)` | Start with the robot facing +Y. |
| `(0, 300)` | 300 mm straight ahead. |
| `(150, 450)` | 150 mm right and 450 mm ahead of the start. |
| `(350, 450)` | 350 mm right and 450 mm ahead of the start. |

The path bends to the right. The program uses `densify_polyline` to fill the gaps with points at most 50 mm apart. Each time through the loop, it drops intermediate points within 80 mm of the robot. It aims at the first remaining point at least 120 mm away, or the last one if all are closer. This is **pure pursuit**. Expect a smooth bend that can cut inside the marks.

### Read one steering update

The shortest way to follow a list of waypoints is `robot.navigation.follow_path(path)`. Like `move()`, that call waits for the whole motion. To check a button during a turn, [example 09](../../programs/examples/09_path_following.py) gives the [state machine](08-state-machines.md#5-trace-the-start-of-a-drive) one steering update at a time.

1. Find `robot.buttons.pressed(2)` and `robot.buttons.was_pressed(2)`. The first checks for a held button. The second catches a tap between updates.
2. In `moving`, find `robot.navigation.pose()`. The heading comes back in degrees. The [planner](../../ros2_ws/src/robot/robot/algorithms/path_planner.py) expects radians, so the example calls `math.radians(heading_deg)`.
3. Find `planner.compute_velocity(...)`. It returns forward speed in mm/s and turn rate in radians per second. `robot.drive.set_velocity(v, math.degrees(omega))` sends one command using the units of the Robot API.
4. After `robot.sleep(1 / 25)`, the loop checks the buttons again. Find the `finally` block. Why does `robot.drive.stop()` run both on arrival and when you cancel?

## 2. Follow the path

1. First verify the [straight drive and turn](07-first-drive.md). Clear the whole area around and between the marks. **This example does not avoid obstacles**, even with a scanner installed.
2. Follow the [floor run checklist](07-first-drive.md#2-prepare-for-each-floor-run), including operator, cutoff and power checks. **Inside Docker**, run once.

   ```sh
   ros2 run robot robot --ros-args -p program:=examples/09_path_following.py
   ```

3. At **IDLE**, press and release **button 1** once and step clear. After two seconds the program starts, resets the pose and prints `MOVING`. **Button 2** cancels a run. Use **Ctrl+C** from the terminal if the button is out of reach. Launch again for a new run.
4. Watch for forward motion, a right bend and a stop near the last mark. Look for `DONE`. Verify the stop, isolate drive power and check **IDLE**. Compare the printed `Final pose` with the measured axle position. The route specifies a final point without requiring a particular final heading.
5. If the turn goes the wrong way, check wheel mapping and the direction you chose for +Y. If the estimate and floor disagree, return to [distance and turn checks](07-first-drive.md#5-diagnose-a-mismatch).

**No LiDAR?** You've completed the route. Continue to [Tutorial 10](10-station-signal.md). The following steps use an RPLidar C1 on the Pi.

## 3. Tell the robot where its scanner is

Power down before attaching the scanner. Follow the [C1 setup guide](../guides/lidar.md#identify-the-device) to check the cable, device rule and `/dev/rplidar`. Keep drive power isolated while checking scans.

A scanner reports distances from its own centre. To relate those distances to the wheels, measure its location in the **robot's frame**. The axes move with the robot.

| Frame | Origin | Positive x | Positive y |
| --- | --- | --- | --- |
| Floor after reset | Axle midpoint at the start | Right on your floor map | Ahead on your floor map |
| Robot | Current axle midpoint | Toward the nose | Toward the robot's left |

Look down at the robot with its nose pointing away from you. Start at the axle midpoint and measure to the scanner's **rotation axis**. In the example, go 80 mm toward the nose, then 15 mm to the right. Right is opposite the robot's positive y arrow, so `y_mm` is **−15**.

![Top view. The robot origin is midway between the drive wheels. Positive x points forward and positive y points left. The LiDAR centre is 80 mm forward and 15 mm right. Its zero direction points forward, so yaw is 0 degrees.](../images/lidar-mount.png)

Edit `robots/my_robot.yaml`. Under `sensors`, update the existing `lidar` section. Replace the example offsets and angle with your measurements and save the file.

```yaml
  lidar:
    enabled: true
    x_mm: 80
    y_mm: -15
    yaw_deg: 0
    min_range_mm: 150
    max_range_mm: 6000
```

`yaw_deg` is the angle from the robot's nose to the scanner's zero direction, positive counterclockwise viewed from above. A scanner facing forward has zero yaw even when mounted off centre. Set the usable range for your sensor. Keep the other sensor entries. An overhead positioning tag, if fitted, uses the same origin and signs for `gps.x_mm` and `gps.y_mm`.

## 4. Prove the robot can see a stationary object

1. Open two [Pi terminals](../guides/linux.md#know-where-commands-run). In each, run `cd ~/Project-NUEVO`, then `./ros2_ws/docker/enter_ros2.sh rpi`. If you already have a Docker shell, reuse it.
2. **Inside Docker, Terminal 1** · Start the enabled sensors and leave this running. If a sensor launch is already running, stop it with **Ctrl+C** first. With [sensor autostart](../guides/sensor-autostart.md), reload the service as described there and skip this command.

   ```sh
   ros2 launch sensors sensors.launch.py
   ```

3. **Inside Docker, Terminal 2** · Check for a scan. A scan contains distances in metres. If the command waits indefinitely, press **Ctrl+C** and check Terminal 1 for device errors.

   ```sh
   ros2 topic echo /scan --once
   ```

4. Put a box at scanner height in front of the stationary robot. Make it the nearest visible object within the configured range. Measure from the **axle midpoint** to the nearest face. Run [example 03](../../programs/examples/03_sensors.py) in Terminal 2.

   ```sh
   ros2 run robot robot --ros-args -p program:=examples/03_sensors.py
   ```

5. Compare `Nearest return` in millimetres with your measurement. Move the box farther away and repeat. If you only see `Waiting for /scan` or `Clear scan`, resolve that first. To check direction, run the read-only program from [Tutorial 5](05-first-ros2-program.md) and [watch the dashboard map](../guides/lidar.md#see-the-scan-on-the-dashboard). Move the box to the robot's left. Its points should move to the same side relative to the robot icon. Stop the program with **Ctrl+C**.

## 5. Navigate to a destination

Remove the box. [Example 10](../../programs/examples/10_obstacle_avoidance.py) resets the pose and calls `robot.navigation.navigate_to(x_mm=-500, y_mm=500)`. Mark the goal **500 mm left and 500 mm ahead** of the start.

1. Leave the sensor launch running. Verify fresh scans, clear the area around the whole route and repeat the [floor run checklist](07-first-drive.md#2-prepare-for-each-floor-run). The robot chooses its own route. It can turn away from the direct line.
2. **Inside Docker, Terminal 2** · Run the example.

   ```sh
   ros2 run robot robot --ros-args -p program:=examples/10_obstacle_avoidance.py
   ```

3. Wait for the prompt, tap **button 1** and step clear. This example waits inside `navigate_to()`. Use **Ctrl+C** to interrupt it during motion. Compare the final pose with the mark. Verify the stop and isolate drive power. A blocked goal can time out. A stale scan stops the navigation command. Investigate before retrying.

LiDAR avoidance cannot guarantee clearance. Objects outside the scan plane may be invisible. Keep people out of the test area. For a first obstacle experiment use the [laptop simulator](../getting-started/laptop.md). Stop manually launched sensors with **Ctrl+C** in Terminal 1 when finished.

**Ready to continue** — You can tell the difference between following a list of points and choosing a route to one goal.

[Next tutorial · Drive to a station and wave](10-station-signal.md) · [End the session](../guides/operation.md#end-a-session)
