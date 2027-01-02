# ROS 2 integration checks on a Raspberry Pi

For a first session use the [laptop simulator](../getting-started/laptop.md) or the [read-only robot guide](../getting-started/robot.md). The checks below assume an instructor has [prepared the Pi](../guides/instructors.md), flashed the Mega and connected it to `/dev/ttyAMA0`. Secure the mechanism and isolate actuator power before startup.

## 1. Start the container

**Pi terminal** · From the project root, start the dashboard and bridge together.

```sh
docker compose -f ros2_ws/docker/docker-compose.rpi.yml up --build --wait
./ros2_ws/docker/check_rpi_runtime.sh
```

Check that the runtime tests pass. Resolve any serial warning and verify [fresh uptime](../getting-started/robot.md) before control tests.

## 2. Verify the workspace

**Pi terminal** · Enter the container.

```sh
./ros2_ws/docker/enter_ros2.sh rpi
```

**Inside Docker** · Check the ROS packages and interfaces.

```sh
ros2 pkg list | grep -E '^(bridge_interfaces|bridge|robot|sensors|vision|rplidar_ros)$'
ros2 interface show bridge_interfaces/msg/DCStateAll
ros2 interface show bridge_interfaces/srv/SetFirmwareState
```

Expect all six packages and both interface definitions.

## 3. Verify the managed bridge

Inside the Pi container run `ros2 node list`. Expect exactly one `/bridge` started by the Pi Compose service. If it is missing or duplicated, check [runtime logs](../guides/operation.md) and [troubleshooting](troubleshooting.md). Do not start a second bridge.

### Check independent sensor and program restarts

With manual startup enabled, follow the [two-terminal workflow](../guides/operation.md#develop-with-two-terminals). Use the supplied uptime program for this check. Inspect `ros2 node list` in a third shell.

1. Start the configured sensors. Expect only the selected Pi drivers alongside the bridge. Check each [sensor topic](../guides/sensor-autostart.md#enable) for fresh data.
2. Start the program, stop it with Ctrl+C, edit the printed text and run it again. Only `/robot` should come and go. Confirm that the changed text appears and the controller remains IDLE.
3. Stop the program, then stop the sensor launch. Check that `/bridge` remains and uptime still advances. Edit a sensor setting and relaunch the group. Verify its effect before starting another program.

## 4. Verify Bridge Topics and Services

Continue in the same container shell.

```bash
ros2 node list
ros2 topic list
ros2 service list | grep set_firmware_state
```

**Pass:**
- `/bridge` appears in node list
- Topics include `/sys_state`, `/dc_state_all`, `/step_state_all`, `/sensor_imu`
- `/set_firmware_state` appears in service list

Stream system state:

```bash
ros2 topic echo /sys_state bridge_interfaces/msg/SystemState --once
```

**Pass:** a message prints with a numeric state and uptime. Compare the state with the Arduino panel.

In a separate Pi terminal, check the web health endpoint.

```bash
curl http://localhost:8000/health
```

**Pass** · Check `mock_mode: false`, `serial_connected: true`, `ros2_mode: true` and [an advancing uptime](../getting-started/robot.md).

> **Stop here for a first connection test.** The following tests enable motion. Proceed only with instructor supervision, a secured mechanism, proper clearance and a verified means of disconnecting actuator power.

---

## 5. Test the Firmware State Service

Inside Docker, once `/sys_state` shows `IDLE`:

```bash
# Transition to RUNNING
ros2 service call /set_firmware_state bridge_interfaces/srv/SetFirmwareState "{target_state: 2}"
```

**Pass:** service returns success; `/sys_state` transitions to `RUNNING`.

```bash
# Return to IDLE
ros2 service call /set_firmware_state bridge_interfaces/srv/SetFirmwareState "{target_state: 1}"
```

**Pass:** transitions back to `IDLE`.

Test ESTOP and recovery:

```bash
ros2 service call /set_firmware_state bridge_interfaces/srv/SetFirmwareState "{target_state: 4}"
ros2 service call /set_firmware_state bridge_interfaces/srv/SetFirmwareState "{target_state: 1}"
```

**Pass:** ESTOP is reached, then recovery to `IDLE` succeeds.

---

## 6. Test DC Motor Topic

From Shell 2:

```bash
# Enter RUNNING first
ros2 service call /set_firmware_state bridge_interfaces/srv/SetFirmwareState "{target_state: 2}"

# Send a velocity command to motor 1
ros2 topic pub --once /dc_set_velocity bridge_interfaces/msg/DCSetVelocity \
  "{motor_number: 1, target_ticks: 200}"
```

**Pass:**
- Motor 1 spins at ~200 ticks/s
- `/dc_state_all` reflects the new target:

```bash
ros2 topic echo /dc_state_all --once
```

Stop the motor:

```bash
ros2 topic pub --once /dc_set_velocity bridge_interfaces/msg/DCSetVelocity \
  "{motor_number: 1, target_ticks: 0}"
ros2 service call /set_firmware_state bridge_interfaces/srv/SetFirmwareState "{target_state: 1}"
```

---

## 7. Inspect the robot program

Review [programs/main.py](../../programs/main.py). With the supplied read-only version, run `ros2 run robot robot` inside the container. Compare uptime with `/sys_state` and confirm the controller remains IDLE after Ctrl+C. Check the [examples table](../../programs/examples/README.md) before selecting another program.

For a stationary status check, watch `ros2 topic echo /io_input_state` in the container and compare `button_mask` with the physical buttons. Do this with the application stopped and actuators isolated.

## 8. Test the NUEVO UI

Open a browser on any device on the same network and go to:

```
http://<raspberry-pi-ip>:8000
```

Sign in with your assigned dashboard account. Review the test plan for each actuator before using its controls.

Work through each panel:

| Panel | Action | Pass condition |
|-------|--------|----------------|
| System | Click **RUNNING** | State indicator changes; motors can be commanded |
| DC Motors | Set a velocity for motor 1 | Motor spins; state feedback updates |
| Steppers | Move stepper to a position | Stepper moves; position feedback updates |
| Servos | Set a servo angle | Servo moves to target angle |
| LEDs | Change NeoPixel colour | LED changes colour |
| Buttons | Press a user button | Indicator in UI updates |
| IMU | Tilt the robot | Accelerometer/gyro values change |
| Power | Check battery voltage | Voltage reading is non-zero and plausible |

---

## 9. Clean Up

Stop motion, confirm IDLE and follow the [shutdown checklist](../guides/operation.md#end-a-session).
