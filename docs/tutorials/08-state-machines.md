# Tutorial 8. Give the robot a memory

[All tutorials](../../README.md#tutorials) · [Previous tutorial](07-first-drive.md) · [Statechart guide](../guides/statecharts/README.md)

**Goal** — Make a green LED stay on after you release a button, then use a different button to switch it off. Then trace how a press and release starts a drive.

You can do this tutorial immediately after [Tutorial 5](05-first-ros2-program.md). Keep the robot stationary and **isolate all actuator power**. Both examples request **RUNNING** to control the LED. Check that nobody else is sending commands.

## 1. Try a button that acts like a switch

1. Check for fresh **IDLE** readings. In a **Pi terminal**, run `cd ~/Project-NUEVO`, then `./ros2_ws/docker/enter_ros2.sh rpi`.
2. Locate buttons 1 and 2 and the [green LED](02-arduino.md#2-check-buttons-limits-and-voltages). Release both buttons. Open [example 02](../../programs/examples/02_buttons_leds.py) to see what it does.
3. **Inside Docker**, run the example. You have about five seconds. Hold button 1 for a second, release it, then press it again.

   ```sh
   ros2 run robot robot --ros-args -p program:=examples/02_buttons_leds.py
   ```

The LED follows your finger. `robot.buttons.pressed(1)` answers “Is it down right now?” Each time through the loop, the program uses that answer to set the LED. It prints `Pressed` or `Released`. Check that the LED goes out and the Mega returns to **IDLE** when the program ends.

## 2. Make the light stay on

Read [example 06](../../programs/examples/06_state_machine.py). Predict what pressing button 2 first will do. **Inside Docker**, run the command below.

```sh
ros2 run robot robot --ros-args -p program:=examples/06_state_machine.py
```

1. Press and release button 2. The program keeps waiting.
2. Tap button 1 and release it. The terminal prints `lit`. The green LED stays on.
3. Hold button 2 until the program exits. The LED goes out. Verify **IDLE**.

If you run out of time, start again. The example checks the buttons 100 times with a 0.1 second pause, giving you about ten seconds.

## 3. Trace the decision

A **state** is what the program remembers between checks. A **transition** is a change from one state to another. Start at the solid dot and follow an arrow when its label applies. The rounded boxes show values of `state`. The double circle marks the end of the program.

![The program starts in waiting with the LED off. A new press of button 1 enters lit. Releasing it leaves the light on. Button 2 while lit or a timeout from either state ends the program and turns the LED off.](../images/led-states.png)

The dashed arrows show the shared time limit. If you press button 1 after eight seconds, roughly how long will the light stay on?

| Current state | What happens | Action | Next state |
| --- | --- | --- | --- |
| `waiting` | Button 1 gets a new press | Turn on LED 1 | `lit` |
| `waiting` | Button 2 alone | Keep waiting | `waiting` |
| `lit` | Release button 1 | Keep the light on | `lit` |
| `lit` | Button 2 is down | Leave the loop and turn the light off | Finished |
| Either | Time runs out | Turn the light off | Finished |

`was_pressed(1)` remembers a new press between checks. Reading it consumes the event. `pressed(2)` checks the current level. The `finally` block turns the LED off when the loop ends or you interrupt it.

The Mega can be in **RUNNING** while your program is either `waiting` or `lit`. The Mega controls permission to operate hardware. You choose the states of the task.

## 4. Change the rules

Try making button 2 turn the light on and button 1 finish. Keep the original example and your `main.py` intact.

1. Open `programs/examples/06_state_machine.py` and [save a copy](../guides/linux.md#edit-a-file) as `programs/light_game.py`.
2. Edit `programs/light_game.py`. Replace `was_pressed(1)` with `was_pressed(2)` and `pressed(2)` in the `elif` line with `pressed(1)`. Update the printed instructions too. Save the file.
3. Verify actuator power is still isolated. Run your version in the same **Docker terminal**.

   ```sh
   ros2 run robot robot --ros-args -p program:=light_game.py
   ```

4. Check both orders of button presses, then run once without pressing anything. Does the LED always end up off?

## 5. Trace the start of a drive

Read [example 09](../../programs/examples/09_path_following.py) with actuator power still off. Find `state = "waiting"` inside `run(robot)`. You can follow the decisions on paper before driving.

![Press button 1 to go from waiting to pressed. Release it to enter countdown. After two seconds, moving begins. Reaching the last point within 25 mm leads to done. Button 2 cancels any active state.](../images/drive-states.png)

| State | Event | What your program does |
| --- | --- | --- |
| `waiting` | `robot.buttons.was_pressed(1)` | Remember the press by setting `state = "pressed"`. |
| `pressed` | `robot.buttons.pressed(1)` becomes false | Start a two-second countdown. |
| `countdown` | The deadline arrives | Call `robot.system.start()`, reset odometry and enter `moving`. |
| `moving` | Another pass through the loop | Read the pose and send one velocity command. |
| `moving` | The last point is within 25 mm | Enter `done`, stop the drive and print the final pose. |
| Any active state | Button 2 | Exit the loop. The `finally` block stops the drive if it started. |

Trace a tap of button 2 during the countdown and again while moving. Which line prevents a second tap of button 1 from queuing a new run? How does the 30-second deadline change meaning when the robot begins moving?

The variable `state` belongs to your Python program. The controller stays in **IDLE** until your code calls `robot.system.start()`.

**Ready to continue** — You can explain why the same button can have different effects depending on the current state. Try drawing your own [statechart](../guides/statecharts/uml_statechart_guide.md) before writing a longer program.

[Next tutorial · Follow a route and navigate with LiDAR](09-navigation.md) · [End the session](../guides/operation.md#end-a-session)
