# Automatic sensor startup on a prepared Pi

Use the [two-terminal workflow](operation.md#develop-with-two-terminals) until the profile and sensors are stable. This option starts the same enabled Pi drivers alongside the bridge whenever the Pi service starts. It leaves student programs stopped.

## Enable

1. End the program, secure the robot and stop the manual sensor launch. Applying this setting recreates the runtime container and closes its shells.
2. On the Pi, add or update this line in `ros2_ws/docker/.env`. Create the file if needed. Git ignores this local setting.

   ```dotenv
   NUEVO_AUTOSTART_SENSORS=1
   ```

3. From the project root on the Pi, apply the setting and inspect startup.

   ```sh
   docker compose -f ros2_ws/docker/docker-compose.rpi.yml up --wait
   docker compose -f ros2_ws/docker/docker-compose.rpi.yml logs --tail 60 ros2_runtime
   ./ros2_ws/docker/enter_ros2.sh rpi
   ```

4. Inside Docker, run `ros2 node list`. Expect one `/bridge` and the enabled nodes from the [profile](../../robots/README.md). Check the relevant topics for fresh readings. The camera feed and Jetson localizer still need their own setup.

| Enabled sensor | Pi node | Topic |
| --- | --- | --- |
| LiDAR | `/rplidar_c1` | `/scan` |
| GPS | `/robot_gps` | `/tag_detections` |
| Vision | `/vision_node` | `/vision/detections` |

Skip the manual sensor launch while automatic startup is active. Review [motion precautions](instructors.md#introduce-motion-deliberately), then run `ros2 run robot robot` whenever you want to execute the current program.

## Update or disable

After a profile edit, stop the program and restart the service from the Pi host with `docker compose -f ros2_ws/docker/docker-compose.rpi.yml restart ros2_runtime`. Reopen the shell and verify the sensors.

To return to manual tuning, stop the program, set `NUEVO_AUTOSTART_SENSORS=0` in the same file and repeat the `up --wait` command. A shell environment variable of the same name takes precedence. Run `unset NUEVO_AUTOSTART_SENSORS` first if you previously exported it.
