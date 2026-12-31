# Student examples

Inside a running [ROS 2 container](../../docs/getting-started/laptop.md), select a file with

```sh
ros2 run robot robot --ros-args -p program:=examples/01_hello_robot.py
```

Replace the filename to try another example. **Review every program before running it on hardware.** RUNNING permits actuator commands. Motion examples start without waiting for a button. Use the [instructor checklist](../../docs/guides/instructors.md#introduce-motion-deliberately).

| Example | Controller and hardware | Laptop simulator | MuJoCo |
| --- | --- | --- | --- |
| [01 Hello robot](01_hello_robot.py) | Read status five times | Yes | Yes |
| [02 Buttons and LEDs](02_buttons_leds.py) | RUNNING, button 1 and green LED | Random buttons, simulated LED | Key 1, console only |
| [03 Sensors](03_sensors.py) | Read nearest LiDAR return from the axle | Simulated obstacles | Empty scene or corridor |
| [04 Motors](04_motors.py) | **Moves one wheel** in its positive motor direction. Raise the wheels first. | Yes | Yes |
| [05 Servos and steppers](05_servos_steppers.py) | **Moves servo 1 and stepper 1**. Check travel, channels and direction first. | Simulated | Unsupported |
| [06 State machine](06_state_machine.py) | RUNNING, buttons 1 and 2 control an LED | Random buttons | Keys 1 and 2, console only |
| [07 Differential drive](07_differential_drive.py) | **Drives 300 mm and turns left 90°** | Yes | Yes |
| [08 Odometry](08_odometry.py) | **Resets the pose and drives 200 mm** | Yes | Yes |
| [09 Path following](09_path_following.py) | **Drives a curved path** using pure pursuit | Yes | Yes |
| [10 Obstacle avoidance](10_obstacle_avoidance.py) | **Drives toward a goal** using LiDAR and a leashed artificial potential field | Yes | Yes |
| [11 Vision](11_vision.py) | Read [camera detections](../../ros2_ws/src/vision/README.md) | Needs an external publisher | Needs an external publisher |

Examples 08–10 reset the world origin. Only 10 uses obstacle avoidance. It requires fresh scans and can time out if the goal is blocked. It cannot guarantee collision avoidance. A missing vision publisher produces a waiting message. The simulations have no overhead positioning service. MuJoCo does not publish the controller IMU topic.

The [previous lane navigation program](../legacy/lane_navigation.py) is available with `-p program:=legacy/lane_navigation.py`. It requests RUNNING, resets odometry and waits for button 1 before driving. It uses internal planner methods and is kept for reference.
