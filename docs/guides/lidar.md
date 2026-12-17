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

**Inside Docker, first terminal** · Check `ros2 topic list`. If an existing driver already publishes `/scan`, skip the launch. Otherwise run the [C1 launch file](../../ros2_ws/src/rplidar_ros/launch/rplidar_c1.launch.py).

```bash
ros2 launch rplidar_ros rplidar_c1.launch.py
```

**Inside Docker, second terminal** · Listen for one scan.

```bash
ros2 topic echo /scan --once
```

A scan includes angles and an array of distances in metres. Compare an object at a known distance with the reading. Check the [mounting offset, heading and units](../reference/coordinates.md) before using points for navigation. Stop only the driver you started with Ctrl+C and leave both shells with `exit`.
