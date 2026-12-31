# Student Robot API

Start with [programs/main.py](../../../programs/main.py). The [robot node](robot/robot_node.py) loads the chosen file, creates a [Robot](robot/student.py) from the [profile](../../../robots/README.md), and calls `run(robot)` while ROS 2 receives messages in the background.

```python
from robot.student import Robot


def run(robot: Robot):
    print(robot.system.state, robot.system.uptime_ms)
```

## Components

| Operation | Student API |
| --- | --- |
| Read status | `robot.system.state`, `uptime_ms`, `warning_flags`, `error_flags` |
| Authorize motion | `robot.system.start()` checks IDLE, confirms drive settings and waits for RUNNING. A failure raises an exception. |
| Read controls | `robot.buttons.pressed(1)` reads the current level. `was_pressed(1)` consumes a press event. |
| Set a light | `robot.leds.set(1, 255)` uses brightness 0–255. |
| Drive one DC motor | `robot.motors.set_velocity(motor, speed_mm_s)`, `robot.motors.disable(motor)`. Channel 1–4, in the motor's own direction. |
| Position a servo | `robot.servos.set_angle(channel, angle_deg)`, `robot.servos.disable(channel)`. Channel 1–16, 0–180°. |
| Move a stepper | `robot.steppers.move(channel, steps)` moves by signed steps on channel 1–4, then disables it. |
| Drive the base | `robot.drive.forward(300)`, `robot.drive.turn(90)`, `robot.drive.stop()`. Positive turns are counterclockwise. |
| Read wheel odometry | `robot.odometry.pose()` returns (x mm, y mm, heading °). `robot.odometry.reset()` sets (0, 0, 90°). |
| Read LiDAR | `robot.lidar.active()`, `robot.lidar.points()` in robot coordinates, mm. An empty scan differs from a missing scan. |
| Navigate | `robot.navigation.pose()` uses fusion when available. `follow_path(waypoints_mm)` uses pure pursuit. `avoid_to(x_mm, y_mm)` requires live LiDAR. Goals use world coordinates. |
| Check localization | `robot.gps.active()` checks for a recent tracked tag. `robot.imu.heading_deg()` gives the estimated heading, using odometry until a calibrated IMU is available. |
| Read vision | `robot.vision.enable()`, `robot.vision.active()`, `robot.vision.detections()` subscribe to and read detections. Start a [vision node](../vision/README.md) separately. |

Start the system before actuator commands or reset. Drive and navigation calls block until completion or failure. Use `speed_mm_s` for travel speed and `timeout_s` for a time limit. A timeout cancels the movement and raises `TimeoutError`. Wrap individual motor and servo use in `try/finally` to disable the channel. Follow the [example progression](../../../programs/examples/README.md) and [supervised test procedure](../../../docs/guides/instructors.md#introduce-motion-deliberately).

## Internals

[student.py](robot/student.py) groups operations and checks status. [robot.py](robot/robot.py) owns ROS interfaces and cached data. [robot_impl/](robot/robot_impl/) contains the hardware, navigation and sensor implementations. The [low-level API](robot/API_REFERENCE.md) and [older examples](robot/examples/README.md) use the original flat interface. Use the [statechart guide](robot/ai_codegen/README.md) for longer missions.
