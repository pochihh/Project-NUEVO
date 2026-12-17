# Troubleshooting Guide

Common issues and fixes for the ROS2 + bridge stack.

---

## Issue: Multiple `/bridge` nodes visible in `ros2 node list`

**Symptom**

```
$ ros2 node list
/bridge
/bridge
/bridge
```

Three (or more) `/bridge` entries appear even after restarting the container.

The bridge appears "read-only": firmware telemetry arrives in the UI normally,
but commands sent from the UI or via `ros2 service call` have no effect.
The bridge console shows bursts of garbled output and repeated connection-close
messages.

**Root cause**

The Pi Compose service owns the UART. A manually launched bridge can compete for the same bytes. A stale ROS discovery entry can also make one bridge appear more than once.

**Fix**

1. Secure the robot and isolate actuator power. On the Pi host, check `lsof /dev/ttyAMA0` and `docker compose -f ros2_ws/docker/docker-compose.rpi.yml ps` from the repository root.
2. If you started an extra bridge manually, stop that specific process with Ctrl+C in its terminal. Check with other operators before stopping a shared service.
3. If needed, restart the Pi service with `./ros2_ws/docker/restart.sh rpi`. It starts its own bridge.
4. [Enter the container](../guides/operation.md) and check `ros2 node list`. If stale entries persist, refresh discovery with `ros2 daemon stop` followed by `ros2 daemon start`. Verify [fresh telemetry](../getting-started/robot.md).

---

## Issue: Bridge starts but cannot send commands to firmware (serial console conflict)

**Symptom**

Bridge connects to `/dev/ttyAMA0` without errors. Firmware telemetry never
arrives, or the bridge immediately prints framing errors on startup. Commands
have no effect.

**Root cause**

The Linux serial console (`getty`) may still be attached to `/dev/ttyAMA0`.
If `console=serial0` was not removed from `/boot/firmware/cmdline.txt`, the OS and the bridge compete for the same UART.

**Fix**

```bash
# Check for the serial console entry
cat /boot/firmware/cmdline.txt | grep serial

# If present, edit the file and remove console=serial0,115200 (or console=ttyAMA0,...)
sudo nano /boot/firmware/cmdline.txt

# Also disable the serial getty service
sudo systemctl disable --now serial-getty@ttyAMA0.service

# Reboot to apply
sudo reboot
```

After reboot, `lsof /dev/ttyAMA0` should show no entries before the bridge is
started.
