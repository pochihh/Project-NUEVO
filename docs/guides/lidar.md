# Add an RPLidar C1

[Guides](../README.md) · [Driver reference](../../ros2_ws/src/rplidar_ros/README.md) · [Coordinate conventions](../reference/coordinates.md)

Use an instructor-prepared Pi with the [bridge running](operation.md). Secure the scanner and keep the robot stationary. Check that the scanner's view is clear.

## Identify the device

**Pi terminal** · From the repository root, inspect the [device rule installer](../../ros2_ws/src/rplidar_ros/scripts/install_udev_rule.sh). An administrator can install it once to give the USB device a stable name.

```bash
sudo bash ros2_ws/src/rplidar_ros/scripts/install_udev_rule.sh
```

Reconnect the scanner as directed by the script and check `ls -l /dev/rplidar`. If the link is missing, check the USB cable and the [driver's device rules](../../ros2_ws/src/rplidar_ros/udev/). Use the intended group permissions for serial access.

## Read a scan

**Pi terminal** · Open two terminals in the project folder and run `./ros2_ws/docker/enter_ros2.sh rpi` in each.

**Inside Docker, first terminal** · Check `ros2 topic list`. If an existing driver already publishes `/scan`, skip the launch. For normal development use the [sensor launcher](operation.md#develop-with-two-terminals) with `sensors.lidar.enabled` set to true. To test the [C1 driver](../../ros2_ws/src/rplidar_ros/launch/rplidar_c1.launch.py) alone, use the following command instead.

```bash
ros2 launch rplidar_ros rplidar_c1.launch.py
```

**Inside Docker, second terminal** · Listen for one scan.

```bash
ros2 topic echo /scan --once
```

A scan includes angles and an array of distances in metres. Compare an object at a known distance with the reading. Check the [mounting offset, heading and units](../reference/coordinates.md) before using points for navigation.

## See the scan on the dashboard

Set `sensors.lidar.enabled` to `true` in the [robot profile](../../robots/README.md) before launching the sensors. Confirm that [main.py](../../programs/main.py) still contains the read-only starter, then run `ros2 run robot robot` in the second terminal.

On the dashboard map, leave **Lidar** enabled. The robot node publishes each scan in world coordinates on `/lidar_world_points`, even in IDLE. Obstacle tracking starts after `robot.system.start()`.

Stop the program with Ctrl+C. Stop only the driver you started and leave both shells with `exit`.
