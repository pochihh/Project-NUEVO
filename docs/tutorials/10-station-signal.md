# Tutorial 10. Drive to a station and wave

[All tutorials](../../README.md#tutorials) · [Previous tutorial](09-navigation.md) · [Robot API](../reference/robot-api.md)

**Goal** — Start a delivery run with a button. The robot travels 200 mm, stops at a taped station, lights the green LED and waves a small flag on a servo arm.

You'll test the drive and arm separately before combining them. Use a light paper flag on an unloaded positional servo. Keep the flag clear of the wheels, wires and people. Leave other actuators disconnected. Work with a supervisor who can cut power to both the arm and drive.

## 1. Test the delivery route

1. Mark the start and station 200 mm apart. Follow [Tutorial 7](07-first-drive.md#3-drive-200-mm) with the servo unpowered. Verify that the axle reaches the station and the robot stops.
2. [Shut down and disconnect power](../guides/operation.md#end-a-session) before fitting the arm.

## 2. Test the arm by itself

1. Repeat the [servo checks in Tutorial 2](02-arduino.md#4-test-a-servo-with-the-pca9685) if you haven't already verified both **1,500 µs** and **1,550 µs** on this servo. Follow that tutorial's disconnection and firmware restoration steps. Stop if either pulse is outside the servo's [permitted travel](https://www.pololu.com/blog/17/servo-control-interface-in-detail).
2. With all power off, connect the servo to PCA9685 **channel 0**. The [Robot API](../../ros2_ws/src/robot/robot/components/servos.py) calls it **servo 1**. Start with the horn removed. Secure the servo body. Confirm the [V+ setting and plug orientation](02-arduino.md#4-test-a-servo-with-the-pca9685).
3. Start the Pi and verify the [dashboard](04-dashboard.md#3-check-live-data). Keep the drive wheels supported and motor power isolated. Open a **Pi terminal** and enter Docker.

   ```sh
   cd ~/Project-NUEVO
   ./ros2_ws/docker/enter_ros2.sh rpi
   ```

4. Read [example 12](../../programs/examples/12_servo_arm.py). Clear the shaft, verify **IDLE** and enable only servo power. **Inside Docker**, run once. The shaft may move immediately.

   ```sh
   ros2 run robot robot --ros-args -p program:=examples/12_servo_arm.py
   ```

   | Printed target | Pulse sent | What to watch for |
   | --- | --- | --- |
   | `90` | 1,500 µs | Shaft goes to its centre position or stays there. |
   | `99` | 1,550 µs | Shaft moves a small amount. |
   | `90` | 1,500 µs | Shaft returns to its starting mark. |

5. The program waits one second at each target and requests servo disable on exit. The printed target is a command. Watch the actual shaft. Cut servo power if it binds, buzzes continuously or moves farther than expected.
6. Isolate power before touching the servo. Fit the horn and paper flag so the whole sweep is clear. Secure the horn. Repeat the test with **drive power still off**. Check that the flag moves out and back without striking anything.

## 3. Rehearse the start signal

Read [example 13](../../programs/examples/13_station_signal.py). Find the `wait_for_start` function in the example. Compare its `waiting` and `pressed` states with [Tutorial 8](08-state-machines.md#5-trace-the-start-of-a-drive). This time the deadline is ten seconds.

With actuator power isolated and the controller in **IDLE**, run the following **inside Docker**. **Leave both buttons alone.**

```sh
ros2 run robot robot --ros-args -p program:=examples/13_station_signal.py
```

After about ten seconds, expect `No start request. Staying idle.` The program exits without starting the controller. If a press was already recorded when the program opened, it asks you to release the button and run again. Wait for the prompt before pressing it.

| What the program sees | What it does |
| --- | --- |
| A new press of button 1 | Remembers `pressed` and waits for release. |
| Release within the time limit | Prints a warning and waits two seconds for everyone to stand clear. |
| Controller accepts startup | Drives 200 mm at a requested 60 mm/s. |
| The move finishes | Pauses half a second, lights the green LED and waves the flag. |
| The arm returns | Requests servo disable, turns the LED off and ends the program. |

![Timing from the end of the drive. After a 0.5 second pause, the LED lights and the servo receives targets of 90, 99 and 90 degrees for one second each. At 3.5 seconds the program disables the servo and turns off the LED.](../images/station-timing.png)

Use **Ctrl+C** to interrupt the blocking `move()` command. The example checks button 2 before driving, before signalling and between servo targets. A press during the drive skips the wave after the robot reaches the station. A drive timeout also skips the wave. The drive uses wheel rotations to estimate arrival. It cannot see the tape or detect an obstacle. Never rely on the two-second delay or the software stop to protect someone in the route.

## 4. Make the delivery

1. With actuator power isolated, put the axle on the start line. Point the robot toward the station. Verify the [floor run checklist](07-first-drive.md#2-prepare-for-each-floor-run). Make sure button 1 is reachable from outside the wheel and arm travel. If it isn't, stop here.
2. Clear the route and arm sweep. Verify fresh **IDLE** readings. Enable the tested supplies. Run example 13 again from the terminal.
3. Wait for the prompt, then press and release button 1 once. Step clear immediately. Watch for the two-second warning, a straight drive, a stop and a wave. Use the physical cutoff if anything moves unexpectedly.
4. Confirm the wheels stopped, the light went out and the Mega returned to **IDLE**. Isolate actuator power before checking the robot. Measure the axle's distance from the station.

**Check the result** — Did the robot wait for a press and release? Did it stop near the station before waving? Did the arm return? A working flag with a missed station points you back to [odometry](07-first-drive.md#5-diagnose-a-mismatch). A successful drive with no wave points you back to the arm-only test.

## 5. Make it your own

Change the arrival signal to blue. Keep `main.py` as your read-only button program so a plain `ros2 run robot robot` remains safe to try.

1. With actuator power isolated, open `programs/examples/13_station_signal.py` and [save a copy](../guides/linux.md#edit-a-file) as `programs/my_delivery.py`.
2. Edit `programs/my_delivery.py`. In both `robot.leds.set` lines, change the first number from `1` to `2`. Leave the button and servo numbers alone. Save and check that both the on and off commands use LED 2.
3. In the same **Docker terminal**, repeat the no-press test in Step 3 using your own command below. Follow the full setup in Step 4 before a powered run.

   ```sh
   ros2 run robot robot --ros-args -p program:=my_delivery.py
   ```

4. Check that the blue LED lights only during the wave. [End the session](../guides/operation.md#end-a-session) and [save your work](../guides/git.md#save-a-change-to-github), staging `programs/my_delivery.py` instead of `programs/main.py`.

[Browse more examples](../../programs/examples/README.md) · [Design another mission](../guides/statecharts/README.md) · [End the session](../guides/operation.md#end-a-session)
