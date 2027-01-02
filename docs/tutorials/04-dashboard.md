# Tutorial 4. Connect the dashboard

[All tutorials](../../README.md#tutorials) · [Previous tutorial](03-raspberry-pi.md) · [Already using a prepared robot?](../getting-started/robot.md)

**Goal** — Confirm that the browser is receiving fresh readings from your Mega. This tutorial keeps the controller in **IDLE**.

**What you need** — The tested board with the production sketch, a prepared Pi 5, an approved power arrangement and a browser on the same trusted network.

## 1. Join the two computers

1. Disconnect battery, USB and any other supplies. Leave actuator power isolated. Check the board revision, standoff heights, header orientation and clearance before fitting the Pi. Remove any UART loopback jumper used during testing.
2. Power the assembly with the approved supply for your build. Let the Pi boot. [Open the Pi's project in VS Code](../guides/linux.md#find-the-project). In the **Pi terminal**, run `hostname -I` to check the Pi's current network address.
3. Edit `robots/my_robot.yaml`. Compare the [robot profile](../../robots/README.md) with your hardware. For example, if you have no LiDAR, set `enabled: false` under `lidar`. Keep the indentation and [save the file](../guides/linux.md#edit-a-file).

## 2. Start the bridge manually

[Docker Engine](https://docs.docker.com/engine/install/linux-postinstall/) normally starts when Ubuntu boots. The **NUEVO container** holds the ROS 2 bridge and dashboard. Start it manually until you're ready for [automatic startup](#5-start-the-bridge-at-boot-optional). The Pi sensor drivers and `programs/main.py` start separately by default.

On the **Pi host**, check what is running. A fresh build from Tutorial 3 has no container yet.

```sh
systemctl is-active docker
docker compose -f ros2_ws/docker/docker-compose.rpi.yml ps -a
```

Expect `active` from the first command. If Docker is inactive, run `sudo systemctl start docker`. On a shared Pi, check with the operator before changing a running service.

Start NUEVO. If you skipped the build in Tutorial 3, add `--build` after `up`. An existing container keeps its previous restart policy until you apply the current configuration with this command.

```sh
docker compose -f ros2_ws/docker/docker-compose.rpi.yml up --wait
```

The first start builds the ROS 2 workspace and can take several minutes. Once the prompt returns, check the running container.

```sh
docker compose -f ros2_ws/docker/docker-compose.rpi.yml ps
./ros2_ws/docker/check_rpi_runtime.sh
```

Expect `ros2_runtime` to be `healthy`, exactly one `/bridge` and zero failed checks. **A serial warning still needs attention, even with zero failures.** Check the [Pi logs and UART](../ros2/troubleshooting.md) before continuing. Leave the bridge running and keep other programs off the UART.

## 3. Check live data

1. In the laptop browser, open `http://<pi-address>:8000/health` with the Pi address from Tutorial 3. Expect `mock_mode` to be false, `ros2_mode` true and `serial_connected` true.
2. Open `http://<pi-address>:8000/`. Use your assigned login or the [initial login](../../nuevo_ui/README.md#initial-local-login) on a fresh installation. Keep the service on a trusted network and have the administrator change default passwords before sharing it.
3. Find **Raspberry Pi** and confirm the bridge connections. In **Arduino**, check the firmware version, **IDLE** and increasing **Uptime**. If you see **RUNNING**, **ERROR** or **ESTOP**, stop and investigate. Leave Start, Reset and actuator controls alone.

![Dashboard showing Pi connection, Arduino state, buttons, supply readings and motor panels in board order.](../images/dashboard.png)

The capture shows an earlier firmware version. Compare your own readings to your hardware. Use the hardware ratings from Tutorial 1 to choose voltage settings.

## 4. Inspect a motor channel

Find **M1** at the lower right of the dashboard. Open the panel without enabling the motor. Inspect **Real-time Data** for position, speed and PWM. A stationary motor can produce a flat trace. When data is available, select **Record CSV**, then **Stop Recording** and save the file. Look for time in seconds and velocity in ticks per second. An empty capture is different from a sequence of zero readings.

## 5. Start the bridge at boot (optional)

For manual startup, skip this section and repeat [Step 2](#2-start-the-bridge-manually) after each reboot. To bring the dashboard and bridge back automatically on this Pi, first confirm fresh readings in **IDLE**. Keep actuator power isolated. Changing the policy can recreate the container and close its shells.

1. On the **Pi host**, run `systemctl is-enabled docker.service`. Expect `enabled`. If disabled, run `sudo systemctl enable --now docker.service` and check again.
2. Edit `ros2_ws/docker/.env`. If it's missing, right-click the `docker` folder in Explorer, choose **New File** and name it `.env`, including the leading dot. Add or update this one line, keep other settings and save. Git ignores this file.

   ```dotenv
   NUEVO_RESTART_POLICY=unless-stopped
   ```

3. Apply the setting and inspect the running container. The last command should print `unless-stopped`.

   ```sh
   docker compose -f ros2_ws/docker/docker-compose.rpi.yml up --wait
   container_id=$(docker compose -f ros2_ws/docker/docker-compose.rpi.yml ps -q ros2_runtime)
   docker inspect --format '{{.HostConfig.RestartPolicy.Name}}' "$container_id"
   ```

4. Leave the container running. Save your work and run `sudo reboot`. SSH disconnects. After the Pi boots, reconnect and run these checks **before** using `up` or `enter_ros2.sh`. Either command could start the container and hide a failed boot test.

   ```sh
   cd ~/Project-NUEVO
   docker compose -f ros2_ws/docker/docker-compose.rpi.yml ps -a
   ```

   If the status says `starting`, repeat the `ps -a` command until it shows `healthy`. Run `./ros2_ws/docker/check_rpi_runtime.sh` and repeat [Step 3](#3-check-live-data) to verify fresh Mega readings. If the container stays stopped, check that Docker is active and review the [startup logs](../guides/operation.md#start-or-inspect-the-bridge).

With [`unless-stopped`](https://docs.docker.com/engine/containers/start-containers-automatically/), Docker also restarts the container if it exits unexpectedly.

- **Pause automatic startup** — Run `docker compose -f ros2_ws/docker/docker-compose.rpi.yml stop`. The container stays stopped across reboots until the next `up --wait`.
- **Return to manual startup** — Set `NUEVO_RESTART_POLICY=no` and repeat the apply and inspect commands above. Expect `no`. The bridge keeps running for this session.
- **Start sensors with the bridge** — Follow [automatic sensor startup](../guides/sensor-autostart.md) once your sensors are tuned. Neither setting runs `programs/main.py`.

**Ready to continue** — The bridge is in real hardware mode, uptime advances and you can identify the monitored motor channel. For stalled readings, follow the [connection checks](../getting-started/robot.md#when-a-check-fails). Leave the bridge running for Tutorial 5 or [end the session](../guides/operation.md#end-a-session).

[Next tutorial · Your first ROS 2 program](05-first-ros2-program.md)
