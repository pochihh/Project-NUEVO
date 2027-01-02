# Configure a differential-drive robot

Edit [my_robot.yaml](my_robot.yaml) on the host. [reference.yaml](reference.yaml) preserves the stock setup. The Pi, laptop simulator and MuJoCo use the same file. Keep the measurements here and the mission in [programs/](../programs/).

For a first build, follow [wheel installation and measurements](../docs/tutorials/06-wheels.md), then [check distance and turns on the floor](../docs/tutorials/07-first-drive.md).

| Setting | What to measure or choose |
| --- | --- |
| `chassis` | Overall length and width in mm for the MuJoCo body. The simplified chassis extends forward from the axle. Check clearance separately when planning a route. |
| `drive.wheel_diameter_mm` | Outside diameter of a driven wheel including the tire. Both wheels use this value. |
| `drive.wheel_spacing_mm` | Center-to-center distance across the drive wheels, called wheel base in the controller. |
| `drive.left`, `drive.right` | Two different DC motor channels, numbered 1–4. Set `inverted: true` where a negative motor velocity drives that side forward. This sign applies to differential drive and odometry. Individual `robot.motors.set_rpm()` commands use signed RPM in the motor's own direction. |
| `sensors.lidar` | Enable scan processing, set the mounting position, yaw and usable range in mm. The simulators use the same placement and range. On the Pi the [sensor launcher](../docs/guides/operation.md#develop-with-two-terminals) starts the [C1 driver](../docs/guides/lidar.md). |
| `sensors.imu` | Enable `/sensor_imu` for calibrated `robot.imu.heading_deg()` readings. [Heading fusion](../docs/reference/robot-api.md#advanced-operations) is optional and defaults to zero IMU weight. |
| `sensors.gps` | Enable [overhead positioning](../ros2_ws/src/global_gps/README.md), select the tracking tag ID and measure the tag's position on the robot. The Pi receiver publishes the selected tag on `/tag_detections`. |
| `sensors.vision.enabled` | Start the [vision node](../ros2_ws/src/vision/README.md) with the Pi sensors. Defaults to false. Call `robot.vision.enable()` in your program to subscribe to detections. |

Measure offsets from the midpoint of the drive axle. Positive x is forward, positive y is left and positive yaw is counterclockwise from forward. See [coordinate conventions](../docs/reference/coordinates.md). Odometry reset puts the axle at (0, 0), facing +y (90°).

**Encoder resolution stays in [firmware](../firmware/arduino/src/config.h).** The controller uses 4× decoding and 1,440 counts per wheel revolution. Python velocity conversion and MuJoCo share the [matching constant](../ros2_ws/src/robot/robot/internal/constants.py). The [mock controller](../nuevo_ui/backend/nuevo_bridge/serial_manager.py) also assumes 1,440 counts. Review these values together if the encoder or decoding mode changes. Servo and stepper channels, angles and step counts go directly in the program.

## Load a profile

Start the [laptop simulator](../docs/getting-started/laptop.md), [MuJoCo](../simulation/mujoco/README.md) or [Pi](../docs/guides/instructors.md) as usual. Stop active programs before changing the profile.

- **Manual Pi sensors** · For changes confined to `sensors`, [restart the sensor launch in Terminal 1](../docs/guides/operation.md#develop-with-two-terminals). This reloads the settings for the next program run. Other profile changes require a service restart.
- **Simulators and [automatic Pi sensors](../docs/guides/sensor-autostart.md)** · Restart the service after any profile edit.

For example, from the project root on a laptop, run

```sh
docker compose -f simulation/compose.yaml restart ros2_runtime
```

To use another file under this folder, select it **before** starting the service. From the project root, for example, run

```sh
export NUEVO_ROBOT_CONFIG=reference.yaml
docker compose -f simulation/compose.yaml up --wait
```

The same environment variable works with `./ros2_ws/docker/enter_ros2.sh rpi` and `./ros2_ws/docker/enter_ros2.sh sim`. Keep it set for that session. Use `unset NUEVO_ROBOT_CONFIG` and start the service again to return to the default. The program rejects conflicting selections and edits that have yet to be reloaded. With native ROS 2 and a symlink build, select a file with `ros2 run robot robot --ros-args -p robot_config:=reference.yaml`. Set the same environment variable for any separately launched simulator.

## Verify before driving

The starter reads status only. A program calling `robot.system.start()` requires a recent, error-free IDLE state. It sends the drive settings through the existing odometry interface, waits for matching values and requests RUNNING. This changes live settings only. A power cycle restores firmware defaults. A matching reply confirms the numbers, not the wiring.

Follow the [supervised checks](../docs/guides/instructors.md#introduce-motion-deliberately). Confirm each wheel direction with the wheels clear, then compare a short straight movement and a turn against measured distance and angle. Check diameter for distance errors and spacing for turn errors.
