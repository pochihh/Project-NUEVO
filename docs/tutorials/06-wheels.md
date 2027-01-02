# Tutorial 6. Which way is forward?

[All tutorials](../../README.md#tutorials) · [Previous tutorial](05-first-ros2-program.md) · [Robot settings](../../robots/README.md)

**Goal** — Fit the wheels, tell NUEVO how big your robot is and prove that both wheels agree on forward. Keep the wheels off the floor for all powered tests in this tutorial.

A **differential drive** steers by changing the speeds of its two wheels. The motors often face opposite directions. A positive command to each motor can make one wheel roll forward and the other roll backward.

## 1. Fit and label the wheels

1. [Shut down the Pi](../guides/operation.md#end-a-session). Disconnect the battery, USB and other supplies. Check that both motors passed the [Arduino motor and encoder tests](02-arduino.md#5-test-a-dc-motor-and-encoder). Resolve any reversed feedback before running the tests below.
2. Mark the front with a tape arrow. Stand behind the robot facing the same way. Mark the motors **L** and **R** from that position.
3. Seat each hub on its shaft and secure it with the fastener specified for that hub. On a D-shaped shaft with a set screw, align the screw with the flat. Check that both tires clear the frame and wires and that the hubs cannot slide off.
4. Put the robot on a flat surface. Both drive tires should touch the floor, point straight ahead and sit on the same axle line. Check that the caster turns freely. Look for a loose hub, a rubbing tire or a tilted wheel.
5. Trace the left motor wires to the driver and its encoder cable to the matching input. Write down the channel, for example **left = M1**. Repeat for the right side. Each motor needs its own channel.

![M1 and M2 driver outputs and the matching M1 encoder connector.](../images/dc-motor-encoder.webp)

## 2. Measure your robot

Use a ruler or calipers. Record **millimetres**. The numbers below describe the [reference robot](../../robots/reference.yaml). Use your own measurements.

![Top view of the reference chassis, 288 mm long and 288 mm wide. The axle midpoint is halfway between the tread centres, 333 mm apart. The side view shows a 74 mm diameter measured through the shaft.](../images/wheel-measurements.png)

| Setting | How to measure it | Example |
| --- | --- | --- |
| `chassis.length_mm` | Front to back of the chassis, parallel to the forward arrow | 288 |
| `chassis.width_mm` | Across the chassis body, perpendicular to the arrow | 288 |
| `drive.wheel_diameter_mm` | Across the outside of a drive tire through the shaft centre, including the tread | 74 |
| `drive.wheel_spacing_mm` | From the middle of the left tire tread to the middle of the right tread, along the axle | 333 |

**Check your measurements.** Measure both tires. The model assumes equal diameters. If the tread centres are hard to reach, measure the outside-to-outside span and the gap between the inside edges, then average them. For example, `(353 + 313) / 2 = 333 mm`. A wheel spacing larger than the chassis width makes sense when the wheels sit outside the body.

Mark the point halfway between the drive wheels. This **axle midpoint** is the point you will track on the floor. The chassis dimensions describe the simulated body. Check the actual clearance of the wheels, arm and any overhangs separately.

## 3. Enter the measurements

1. Secure the robot on stable supports so both wheels can spin freely. Keep all actuator power isolated. Start the Pi and [check the bridge](04-dashboard.md#2-start-the-bridge-manually).
2. Edit `robots/my_robot.yaml`. This settings file is shared by the Pi and simulators. Each indented line belongs to the heading above it.
3. Find `chassis` and `drive`. Edit the existing numbers and motor channels. Keep `name` and `sensors` in the file. Use spaces and keep the indentation as shown.

   ```yaml
   chassis:
     length_mm: 288
     width_mm: 288

   drive:
     type: differential
     wheel_diameter_mm: 74
     wheel_spacing_mm: 333
     left:  {motor: 1, inverted: false}
     right: {motor: 2, inverted: true}
   ```

4. For `motor`, use the number you traced in Step 1. We'll check `inverted` next. Save the file. In the **Pi terminal**, run `git diff -- robots/my_robot.yaml` to review your edits. Press **q** if a viewer opens.
5. With programs and sensors stopped, reload the profile on the **Pi host**. Restarting closes any open Docker shells.

   ```sh
   ./ros2_ws/docker/restart.sh rpi
   ./ros2_ws/docker/check_rpi_runtime.sh
   ```

Wait for a healthy bridge, no serial warning and fresh **IDLE** readings. If startup fails, check the indentation, positive dimensions and two distinct motor numbers from 1 to 4. The [profile guide](../../robots/README.md) explains the other settings. Encoder counts stay in firmware.

## 4. Test one motor at a time

Use one operator and a supervisor with access to the physical disconnect. Keep hands, clothing and cables away from the wheels. Stop and isolate power if a wheel races, the wrong wheel turns, feedback is missing or a wheel fails to stop.

1. With power isolated, mark the top of each tire with chalk. Follow the mark over the top of the wheel. When it moves toward the front arrow, that wheel would drive the robot forward.
2. Read [example 04](../../programs/examples/04_motors.py). It selects the configured **left** motor, requests **RUNNING**, commands +12 RPM for 0.3 seconds and disables that motor. It starts immediately. This is a short nudge, so watch closely.
3. **Pi terminal** · Run `./ros2_ws/docker/enter_ros2.sh rpi`. Verify **IDLE** and clear the wheels. Enable only the approved drive supply for this test. Confirm the battery reading on the dashboard. The [firmware](../../firmware/docs/communication_and_state.md) requires a detected battery for DC motors.
4. **Inside Docker** · Run the left test once.

   ```sh
   ros2 run robot robot --ros-args -p program:=examples/04_motors.py
   ```

5. Check that only the left wheel moved and stopped. Record whether the tread moved forward or backward. Verify **IDLE** and isolate drive power. If the wheel didn't move, investigate the motor and encoder before continuing.
6. Open `programs/examples/04_motors.py` and [save a copy](../guides/linux.md#edit-a-file) as `programs/check_right.py`. Edit the copy. Change `robot.config.drive.left.motor` to `robot.config.drive.right.motor` and save. Check that only the right motor is selected. Repeat the clearance and power checks, then run the right test in the same **Docker terminal**.

   ```sh
   ros2 run robot robot --ros-args -p program:=check_right.py
   ```

7. Record the right tread direction. Verify the stop and **IDLE**, isolate drive power and type `exit`.

## 5. Make both wheels agree

For each side, set `inverted: false` if +12 RPM moved the top of the tire forward. Set `inverted: true` if it moved backward. Repeat Step 3 to save and reload any changes.

These settings tell the drive and position estimate how to interpret each motor. **Example 04 always uses the raw motor direction**, so it will look the same after changing `inverted`. To test the combined result, keep the wheels raised.

1. Enter Docker again. Clear the wheels, verify **IDLE** and enable drive power.
2. This is your first two-wheel test. [Example 08](../../programs/examples/08_odometry.py) waits in **IDLE**. With both buttons released and the wheels still raised, run it once.

   ```sh
   ros2 run robot robot --ros-args -p program:=examples/08_odometry.py
   ```

3. At the prompt, tap **button 1** within 30 seconds. Release it and step clear during the two-second pause. The example uses `wait_for(1, timeout_s=30)` to wait and `was_pressed(1)` to check that it saw a new press. It calls `robot.system.start()` before commanding 200 mm of travel. Have the terminal operator press **Ctrl+C** during this test. Verify that both wheels stop and the controller returns to **IDLE**. If they keep moving, use the physical disconnect.
4. Run the command again and give a fresh press and release. Let it finish this time. Both tire tops should move toward the arrow, then stop. Isolate power and confirm **IDLE**. If one wheel spins backward, recheck its channel and sign. If the robot reports travel while sitting on its supports, you've discovered what the encoders measure. They count rotations even when the tires never touch the floor.

**Ready to continue** — You can identify both motor channels, explain your four measurements and demonstrate a forward command with both wheels clear. Leave drive power off while moving the robot.

[Next tutorial · Drive to a tape mark and turn](07-first-drive.md) · [End the session](../guides/operation.md#end-a-session)
