# Sensor coordinates and mounting offsets

[Learn with NUEVO](../README.md) · [LiDAR guide](../guides/lidar.md) · [Calibration values](../../robots/my_robot.yaml)

A scanner measures from its own centre. A rover plans from its body origin. A camera above the floor measures positions in a fixed world frame. Relating these three frames is what lets a robot turn without making stationary objects appear to move.

| Frame | Origin and axes |
| --- | --- |
| Robot body | Midpoint between the drive wheels on the reference base. Positive x points forward and positive y points left. |
| World | A fixed origin chosen for the workspace. Heading is measured counterclockwise from positive world x, in radians. |
| Sensor | The mounting point and orientation of a particular sensor. The LiDAR message describes its angles and ranges in its own frame. |

## Calibrate a different chassis

1. Mark the robot origin and its forward direction. Measure the scanner centre relative to the mark in millimetres. For a scanner 80 mm ahead and 15 mm to the right, use x = 80 and y = −15.
2. Set `sensors.lidar.x_mm`, `y_mm`, `yaw_deg` and the usable range in the [robot profile](../../robots/README.md).
3. For an overhead tag, measure from the body origin to the tag centre. Set `sensors.gps.x_mm` and `y_mm`. A global positioning offset translates world coordinates and is a separate correction.
4. Compare a known object straight ahead and then to the left with [the measured scan](../guides/lidar.md). Check signs, units and alignment before using the measurements for navigation. The ROS scan reports metres. The robot API uses millimetres for these offsets.

The [sensor components](../../ros2_ws/src/robot/robot/components/sensors.py) apply these transforms. The [student API](robot-api.md) reports heading in degrees. ROS kinematics and internal planners use radians.
