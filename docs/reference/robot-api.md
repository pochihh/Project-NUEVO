# Robot API

Write your mission in [programs/main.py](../../programs/main.py). The [runner](../../ros2_ws/src/robot/robot/robot_node.py) loads the [robot profile](../../robots/README.md), connects to ROS 2 and calls `run(robot)`. You control the sequence of actions and any [mission states](../guides/statecharts/README.md).

```python
from robot import Robot


def run(robot: Robot):
    while robot.ok():
        print(robot.config.name, robot.system.state, robot.system.uptime_ms)
        robot.sleep(1)
```

Read-only programs can leave the controller in IDLE. Before operating actuators or resetting odometry, follow the [supervised test procedure](../guides/instructors.md#introduce-motion-deliberately) and call `robot.system.start()`.

[Run a program](../../programs/README.md) · [Examples](../../programs/examples/README.md) · [Advanced operations](#advanced-operations) · [Package layout](../../ros2_ws/src/robot/README.md) · [All documentation](../README.md)

## Program and controls

| Component | Operations | Behavior |
| --- | --- | --- |
| `robot` | `ok()`, `sleep(seconds)`, `config` | Check controller health in loops and pauses. Read the selected profile through `config`. |
| `robot.system` | `start()`, `state`, `uptime_ms`, `error_flags`, `warning_flags` | Startup requires IDLE with no errors, confirms drive settings and waits for RUNNING. The four status fields are read-only. |
| `robot.buttons` | `pressed(button)`, `was_pressed(button)`, `wait_for(button, timeout_s=None)` | Buttons 1–10. Check a held button, read a press event or wait for a press. |
| `robot.limits` | `triggered(channel)`, `was_triggered(channel)`, `wait_for(channel, timeout_s=None)` | Switches 1–8. Check the level, read a trigger event or wait for a trigger. |
| `robot.leds` | `set(led, brightness)`, `set_neopixel(index, red, green, blue)` | LEDs 0–4. Pixel indices start at 0. Brightness and RGB values use 0–255. |

Both `was_pressed()` and `was_triggered()` consume the event unless you pass `consume=False`. A wait returns `True` for an already active input or a new activation, and `False` on timeout or ROS shutdown. Waiting leaves the event available to read. Missing controller status or loss of RUNNING after startup raises an error.

## Motion

| Component | Operations | Behavior |
| --- | --- | --- |
| `robot.motors` | `set_rpm(channel, rpm)`, `disable(channel)` | DC channels 1–4. Signed revolutions per minute use the motor's own direction, independent of wheel diameter and drive inversion. |
| `robot.servos` | `set_angle(channel, angle_deg)`, `disable(channel)` | Channels 1–16, angles 0–180°. |
| `robot.steppers` | `move(channel, steps, timeout_s=5)` | Channels 1–4. Move by signed steps, then disable the channel. |
| `robot.drive` | `move(distance_mm, speed_mm_s=100, timeout_s=10)`, `turn(angle_deg, timeout_s=10)` | `move(-200)` reverses 200 mm. Use a positive speed. `turn(90)` turns left by 90°. |
| `robot.drive` | `set_velocity(linear_mm_s, angular_deg_s)`, `stop()` | Send one velocity command per control-loop iteration. Positive values move forward and turn left. `stop()` commands zero wheel speed and keeps the controller in RUNNING. |
| `robot.navigation` | `follow_path(waypoints_mm, speed_mm_s=100, timeout_s=30)` | Follow a list of world `(x, y)` points with pure pursuit. This operation has no obstacle avoidance. |
| `robot.navigation` | `navigate_to(x_mm, y_mm, speed_mm_s=100, timeout_s=30)` | Approach one world goal with obstacle avoidance. Requires live LiDAR. A blocked goal can time out. |

Distance, turn, stepper and navigation commands block until completion or failure. A motion timeout stops the operation and raises `TimeoutError`. Use `try/finally` to disable individual motors and servos or call `robot.drive.stop()` after a velocity loop.

After a start request, the runner cancels motion, disables the drive and sends STOP on return, interruption or exception. Faults stay latched.

## Position and sensing

| Component | Operations | Reading |
| --- | --- | --- |
| `robot.odometry` | `pose()`, `velocity()`, `reset()` | Wheel pose `(x_mm, y_mm, heading_deg)` and velocity `(vx_mm_s, vy_mm_s, angular_deg_s)`. Reset sets the wheel pose to `(0, 0, 90°)`. |
| `robot.imu` | `active()`, `heading_deg()` | Calibrated IMU yaw in degrees. The sensor reference can differ from the odometry reset heading. |
| `robot.gps` | `active()`, `position()` | Latest overhead tag fix in world `(x_mm, y_mm)`, corrected for the tag's mounting offset. |
| `robot.navigation` | `pose()` | Estimated `(x_mm, y_mm, heading_deg)` used by the planners. Wheel odometry supplies the baseline. GPS corrects position and optional IMU correction works independently of GPS. |
| `robot.lidar` | `active()`, `points()` | `points()` returns [robot-relative](coordinates.md) `(x_mm, y_mm)` pairs. With LiDAR enabled, the robot node sends scans to the [dashboard map](../guides/lidar.md#see-the-scan-on-the-dashboard) automatically. |
| `robot.vision` | `enable()`, `active()`, `detections(class_name=None)`, `has_detection(class_name, min_confidence=0.0)` | Enable [vision in the Pi sensor launch](../../ros2_ws/src/vision/README.md#launch-integration) or supply a detection publisher. Call `enable()` once to subscribe. Each detection contains class, confidence, bounding box and attributes. |

Check `active()` for a usable reading within the last second. Direct sensor reads raise `RuntimeError` on missing or stale data. An empty scan or frame is valid. Pose and velocity require wheel data within 0.5 seconds. After GPS drops out, navigation continues from the last corrected position using wheel motion.

## Advanced operations

These methods live on the same components. Names beginning with `_` are private implementation details.

| Component | Operations | Purpose |
| --- | --- | --- |
| `robot.system` | `power()` | Last reported `battery_mv`, `rail_5v_mv` and `servo_rail_mv` as a dictionary, or `None` before telemetry arrives. |
| `robot.motors` | `pid(channel, loop_type)` | Cached gains and limits for position (0) or velocity (1). Returns `None` until a PID response arrives. |
| `robot.odometry` | `wait_for_pose_update(timeout_s=None)` | Wait for the next wheel sample. Returns a boolean like the input waits. |
| `robot.odometry` | `set_orientation_fusion_alpha(alpha)`, `set_position_fusion_alpha(alpha)` | Complementary filter weights from 0 to 1. Defaults are 0 for IMU heading and 0.10 for GPS position. Align the IMU and world axes before enabling heading correction. |
| `robot.odometry` | `set_orientation_fusion_strategy(strategy)`, `set_position_fusion_strategy(strategy)` | Select a compatible [estimator](../../ros2_ws/src/robot/robot/algorithms/sensor_fusion.py). |
| `robot.odometry` | `save_trajectory_image(path="trajectory.png")` | Plot wheel and estimated paths recorded during operation. Requires Matplotlib. |
| `robot.lidar` | `obstacle_tracks(include_unconfirmed=False)` | World-frame obstacle disks with ID, centre, radius in mm and hit count. Tracking runs after startup. |
| `robot.vision` | `image_size()`, `attribute(class_name, attribute_name, default=None, min_confidence=0.0)` | Read frame dimensions in pixels or an attribute from the highest-confidence matching detection. |
