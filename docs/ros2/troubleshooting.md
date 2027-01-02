# Troubleshoot Docker and ROS 2

[First laptop session](../getting-started/laptop.md) · [Pi operation](../guides/operation.md) · [Docker commands](../../ros2_ws/docker/README.md)

## Start with the source of the data

**Browser** · Open `/health` at the same address as your dashboard. Check these fields before sending a command.

| Field | Laptop simulator | Prepared Pi |
| --- | --- | --- |
| `mock_mode` | `true` | `false` |
| `ros2_mode` | `true` | `true` |
| `serial_connected` | Can be true for the simulated port | Must be true for a connected Mega |

**Host terminal** · If the browser cannot connect, run `docker compose ps -a` and `docker compose logs --tail 60` from `simulation/` on a laptop. On the Pi, run both commands from the project root and insert `-f ros2_ws/docker/docker-compose.rpi.yml` after `docker compose`. Look for the first build or startup error. If you updated the software, repeat the [first build command](../../ros2_ws/docker/README.md#choose-a-runtime) for your host.

**Inside Docker** · If the first topic lookup reports an unknown type, discovery may still be starting. Run `ros2 node list` and supply the type explicitly.

```sh
ros2 topic echo /sys_state bridge_interfaces/msg/SystemState --field uptime_ms --once
```

Repeat to confirm a larger value. If it waits indefinitely, press Ctrl+C. Check that you see one `/bridge` and verify the mode above. On a Pi, inspect the serial connection with your instructor.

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

Run `cat /proc/cmdline` to check the active boot settings. If you see `console=serial0,115200` or `console=ttyAMA0,115200`, follow the [manual UART setup](rpi_setup.md#enable-uart-on-a-pi-5) to edit the boot command line with administrator access.

Before rebooting, disable the serial login service on the bridge port.

```bash
sudo systemctl disable --now serial-getty@ttyAMA0.service
sudo reboot
```

After reboot, `lsof /dev/ttyAMA0` should show no entries before the bridge is
started.
