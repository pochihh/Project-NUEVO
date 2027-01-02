# Raspberry Pi Setup

These are manual configuration notes for instructors. Start with [Pi preparation](../guides/instructors.md). The camera is optional.

## Enable UART on a Pi 5

These boot files require administrator access. Back them up before editing. Edit `/boot/firmware/config.txt` and check for these two settings.

```text
enable_uart=1
dtoverlay=uart0-pi5
```

Edit the active boot command line in `/boot/firmware/cmdline.txt` or `/boot/firmware/current/cmdline.txt`, depending on your image. Remove any serial console entries for the bridge port, such as the following. Keep the remaining options on one line.

```text
console=serial0,115200
console=ttyAMA0,115200
```

Save the file and reboot.

## Verify
```
ls -l /dev/ttyAMA0
```

You should see something like:
```bash
crw-rw---- 1 root dialout 204, 64 Mar 10 14:02 /dev/ttyAMA0
```

The current bridge runtime uses:

```text
/dev/ttyAMA0 @ 200000 baud
```

## Enable the Pi Camera Service

The Pi CSI camera runs on the Pi host and is exposed to Docker through a
v4l2loopback device. Run this once from the repository root on the Raspberry Pi
host:

```bash
./ros2_ws/host_camera/install.sh
```

The installer sets up:

```text
/dev/video10
```

as the Project NUEVO virtual camera, installs the native Ubuntu camera packages
(`libcamera-tools`, `rpicam-apps-lite` or `rpicam-apps`, v4l2loopback, and
ffmpeg), and enables `pi-camera-feed.service` so the feed starts
automatically at boot and restarts after failures.

If the installer changed boot camera config, reboot the Pi before validating
the camera path.

After the ROS2 image is built/running, verify both host and Docker access:

```bash
docker compose -f ros2_ws/docker/docker-compose.rpi.yml build
./ros2_ws/host_camera/check.sh
```

Expected test images:

```text
/tmp/pi_camera_check/host_loopback.jpg
/tmp/pi_camera_check/docker_loopback.jpg
```

Useful service commands:

```bash
sudo systemctl status pi-camera-feed.service
sudo systemctl restart pi-camera-feed.service
sudo journalctl -u pi-camera-feed.service -f
```

### Camera compatibility note

Default camera policy:

```text
camera_auto_detect=1
display_auto_detect=1
```

That keeps most camera modules working without a hardcoded overlay.

Known camera exception:
- **Arducam 12MP IMX708 Camera Module 3** on Pi 5 may fail with auto-detect
- validated fallback:

```text
camera_auto_detect=0
dtoverlay=imx708,cam0
display_auto_detect=1
```

This fallback is module-specific. Do not make it the global default unless that
camera is the intended hardware.
