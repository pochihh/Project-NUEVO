# Sensor coordinates and mounting offsets

[Learn with NUEVO](../README.md) · [LiDAR guide](../guides/lidar.md) · [Calibration values](../../ros2_ws/src/robot/robot/hardware_map.py)

A scanner measures from its own centre. A rover plans from its body origin. A camera above the floor measures positions in a fixed world frame. Relating these three frames is what lets a robot turn without making stationary objects appear to move.

| Frame | Origin and axes |
| --- | --- |
| Robot body | Midpoint between the drive wheels on the reference base. Positive x points forward and positive y points left. |
| World | A fixed origin chosen for the workspace. Heading is measured counterclockwise from positive world x, in radians. |
| Sensor | The mounting point and orientation of a particular sensor. The LiDAR message describes its angles and ranges in its own frame. |

## Calibrate a different chassis

1. Mark the robot origin and its forward direction. Measure the scanner centre relative to the mark in millimetres. For a scanner 80 mm ahead and 15 mm to the right, use x = 80 and y = −15.
2. Check `LIDAR_MOUNT_X_MM`, `LIDAR_MOUNT_Y_MM` and `LIDAR_MOUNT_THETA_DEG` in [hardware_map.py](../../ros2_ws/src/robot/robot/hardware_map.py). The mounting angle is in degrees. Inspect the configured field of view and usable distance limits.
3. For an overhead tag, measure from the body origin to the tag centre. Set `TAG_BODY_OFFSET_X_MM` and `TAG_BODY_OFFSET_Y_MM` or use `robot.set_tag_body_offset(x_mm, y_mm)`. A global positioning offset translates the world coordinates and is a separate correction.
4. Compare a known object straight ahead and then to the left with [the measured scan](../guides/lidar.md). Check signs, units and alignment before using the measurements for navigation. The ROS scan reports metres. The robot API uses millimetres for these offsets.

See the [scan conversion](../../ros2_ws/src/robot/robot/lidar_scan.py) and [sensor implementation](../../ros2_ws/src/robot/robot/robot_impl/sensors.py) for the transforms applied by the robot.
