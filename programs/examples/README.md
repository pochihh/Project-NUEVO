# Student examples

Inside a running [ROS 2 container](../../docs/getting-started/laptop.md), select a file with

```sh
ros2 run robot robot --ros-args -p program:=examples/01_hello_robot.py
```

Replace the filename to try another example. **Review every program before running it on hardware.** RUNNING permits actuator commands. Bench examples 04, 05 and 12 can move immediately. **Drive examples 07–10 and 13 wait in IDLE.** Press and release button 1 at the prompt and step clear. The programs give you two seconds to step clear. Use **Ctrl+C** to interrupt motion. Relaunch for each run. Use the [instructor checklist](../../docs/guides/instructors.md#introduce-motion-deliberately).

| Example | Controller and hardware | Laptop simulator | MuJoCo |
| --- | --- | --- | --- |
| [01 Hello robot](01_hello_robot.py) | Read status five times | Yes | Yes |
| [02 Buttons and LEDs](02_buttons_leds.py) | RUNNING, button 1 and green LED | [Simulated button taps](../../docs/getting-started/laptop.md#try-the-drive-buttons), simulated LED | Key 1, console only |
| [03 Sensors](03_sensors.py) | Read nearest LiDAR return from the axle | Simulated obstacles | Empty scene or corridor |
| [04 Motors](04_motors.py) | **Moves one wheel** at +12 RPM in its own direction for 0.3 seconds. Raise the wheels first. | Yes | Yes |
| [05 Servos and steppers](05_servos_steppers.py) | **Moves servo 1 and stepper 1**. Check travel, channels and direction first. | Simulated | Unsupported |
| [06 State machine](06_state_machine.py) | RUNNING, buttons 1 and 2 control an LED | Simulated button taps | Keys 1 and 2, console only |
| [07 Differential drive](07_differential_drive.py) | **Drives 300 mm and turns left 90°** | Yes | Yes |
| [08 Odometry](08_odometry.py) | **Resets the pose and drives 200 mm** | Yes | Yes |
| [09 Path following](09_path_following.py) | **Drives a curved path** with a state machine. Button 2 cancels during motion. | Yes | Yes |
| [10 Obstacle avoidance](10_obstacle_avoidance.py) | **Drives toward a goal** using LiDAR and a leashed artificial potential field | Yes | Yes |
| [11 Vision](11_vision.py) | Read [camera detections](../../ros2_ws/src/vision/README.md) | Needs an external publisher | Needs an external publisher |
| [12 Servo arm](12_servo_arm.py) | **Moves servo 1** through 90°, 99° and 90°. [Verify the travel first](../../docs/tutorials/10-station-signal.md#2-test-the-arm-by-itself). | Simulated pulses | Unsupported |
| [13 Station signal](13_station_signal.py) | **Drives 200 mm and waves servo 1** after button 1 is pressed and released. [Rehearse the task](../../docs/tutorials/10-station-signal.md). | Simulated button taps and servo | Servo unsupported |

For examples 07–10 and 13, the start window is 30 seconds (10 seconds for 13). Use [simulated button taps](../../docs/getting-started/laptop.md#try-the-drive-buttons) in the laptop simulator and keys **1** and **2** in MuJoCo. Keep a physical cutoff available on hardware.

**Which examples check button 2 while driving?** Only 09 checks it on every steering update. Examples 07, 08, 10 and 13 check it before driving. Their `move()`, `turn()` and `navigate_to()` calls block until they finish or fail. Use **Ctrl+C** during those calls.

Examples 08–10 reset the world origin. Only 10 uses obstacle avoidance. It requires fresh scans and can time out if the goal is blocked. It cannot guarantee collision avoidance. A missing vision publisher produces a waiting message. The simulations have no overhead positioning service. The laptop mock reports an uncalibrated IMU. MuJoCo does not publish the controller IMU topic. In both cases `robot.imu.active()` is false.

[Write your own program](../README.md) · [Robot API](../../docs/reference/robot-api.md) · [All documentation](../../docs/README.md)
