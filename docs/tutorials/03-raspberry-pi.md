# Tutorial 3. Set up the Raspberry Pi

[All tutorials](../../README.md#tutorials) · [Previous tutorial](02-arduino.md) · [Linux and VS Code](../guides/linux.md) · [Git basics](../guides/git.md)

**Goal** — Write Ubuntu to a microSD card, boot the Pi on its own, clone your fork and build the Docker image. Leave the Mega and controller board disconnected until [Tutorial 4](04-dashboard.md).

> [!WARNING]
> This tutorial reproduces the project's **Ubuntu Server 25.10 (64-bit)** Pi setup. [Ubuntu ended support on July 9, 2026](https://lists.ubuntu.com/archives/ubuntu-announce/2026-July/000325.html). The Pi receives no further security updates for this release. Use a private test network with no inbound access from the internet. For a new deployment, choose a [supported Ubuntu release](https://ubuntu.com/download/raspberry-pi) and verify hardware compatibility first.

Already have a working card? Keep your files and start with the [first boot checks](#2-boot-and-sign-in). If the Pi already runs NUEVO, go to [everyday operation](../guides/operation.md).

## 1. Prepare the microSD card

Gather a Raspberry Pi 5, a suitable standalone USB-C supply, a **microSD card** (64 GB recommended for Docker builds), a card reader and a laptop. For the first boot, have an Ethernet cable, a monitor with a micro-HDMI cable and a USB keyboard available. You'll need internet access for package downloads.

1. On the **laptop**, install [Raspberry Pi Imager](https://www.raspberrypi.com/software/). Back up the card and unplug other removable drives. **Writing the image erases the selected drive.**
2. Open [Ubuntu's 25.10 image directory](https://cdimage.ubuntu.com/ubuntu/releases/25.10/release/). Download the **preinstalled server image for Raspberry Pi** named `ubuntu-25.10-preinstalled-server-arm64+raspi.img.xz`. Leave it compressed.
3. Check the download against [Ubuntu's SHA256SUMS](https://cdimage.ubuntu.com/ubuntu/releases/25.10/release/SHA256SUMS). Open a terminal in the download folder and use the command for your laptop.

   | Laptop | Command |
   | --- | --- |
   | Windows PowerShell | `Get-FileHash .\ubuntu-25.10-preinstalled-server-arm64+raspi.img.xz -Algorithm SHA256` |
   | macOS | `shasum -a 256 ubuntu-25.10-preinstalled-server-arm64+raspi.img.xz` |
   | Linux | `sha256sum ubuntu-25.10-preinstalled-server-arm64+raspi.img.xz` |

   All 64 hexadecimal characters should match the line for that filename. Uppercase and lowercase are equivalent. If they differ, discard the download and try again.

4. Insert the card. In [Imager](https://www.raspberrypi.com/documentation/computers/imager.html), select **Device → Raspberry Pi 5**, then **OS → Use custom** and open the downloaded `.img.xz` file. This works even when 25.10 is missing from the OS list.
5. Under **Storage**, match the card reader and capacity to your card. Keep **Exclude system drives** selected. If unsure, unplug the reader, see which entry disappears and reconnect it.
6. If **Customisation** appears, set a unique hostname, username and strong password. Configure Wi-Fi if needed and enable SSH for remote access. Use your public key if you have one. If this tab is missing, use the monitor and keyboard in Step 2.
7. Review the device, image filename and target card on the **Writing** screen. Confirm the erase, let both writing and verification finish, then eject the card. If verification fails, try the write again with a different reader or card.

## 2. Boot and sign in

1. With the Pi off, insert the microSD card. Connect the display and keyboard. For a headless setup, use the network and SSH credentials you configured in Imager. Find the Pi's address in your router's device list.
2. Connect standalone power. Ubuntu Server shows a text console. Allow several minutes for `cloud-init` to configure the first boot. Press **Enter** to bring back the login prompt if messages cover it.
3. Use the account you set up. With an [unmodified Ubuntu Server image](https://ubuntu.com/hardware/docs/boards/how-to/ubuntu_supported/raspberry-pi/), sign in **locally** with username `ubuntu` and password `ubuntu`. Enter the current password again when prompted, then choose and confirm a unique password **before connecting Ethernet**. Characters stay hidden while typing.
4. Connect to your trusted network. Run the checks below on the **Pi**, using its keyboard or a [VS Code terminal connected over SSH](../guides/linux.md#connect-to-the-pi).

```sh
cloud-init status --wait
grep -E '^(NAME|VERSION_ID)=' /etc/os-release
uname -m
whoami
hostname -I
df -h /
```

| Check | Expected result |
| --- | --- |
| First boot | `status: done`. For errors, run `cloud-init status --long` and resolve them before setup. |
| OS and processor | `Ubuntu`, `VERSION_ID="25.10"` and `aarch64`. This is the Pi host. Docker supplies ROS 2 Jazzy separately. |
| Account and network | Your username and a network address. Record the Pi's LAN address for the dashboard, for example `192.168.1.42`. If blank, check Ethernet or Wi-Fi. |
| Storage | The `Avail` column shows free space on `/`. Make room for several gigabytes of images and build files. |

## 3. Get the project from your fork

On your laptop, follow [Linux and VS Code](../guides/linux.md#connect-to-the-pi) to set up **Remote - SSH** if you haven't already. Return here when the lower-left corner of VS Code shows **SSH** and the Pi's address or name.

In the connected window, use your **Pi terminal** or open one with **Terminal → New Terminal**. Run one line at a time.

```sh
sudo apt update
sudo apt install -y git curl
git --version
```

Expect a Git version number. If Ubuntu reports missing `questing` package indexes or signature errors, stop here. Check the network, system clock and availability of the [Ubuntu ARM package repository](https://ports.ubuntu.com/ubuntu-ports/dists/questing/). Keep package verification enabled.

**Use your own fork for project work.** Reuse the fork from Tutorial 2. If you need one, [create it on GitHub](../guides/git.md#create-your-fork-once). The laptop and Pi each need their own working copy of that same fork.

![Fork the original project once on GitHub. Clone your fork onto both the laptop and the Pi. Push commits from one computer and pull them on the other.](../images/fork-and-clones.png)

On your fork's page, copy the URL under **Code → HTTPS**. Replace `YOUR-GITHUB-NAME` below with your GitHub username. If a checkout already exists on the Pi, [check its remotes first](../guides/git.md#clone-your-fork-on-each-computer).

```sh
cd ~
git clone https://github.com/YOUR-GITHUB-NAME/Project-NUEVO.git
cd Project-NUEVO
git remote add upstream https://github.com/pochihh/Project-NUEVO.git
git remote -v
git status
ls
```

Check that `origin` names your fork and `upstream` names `pochihh/Project-NUEVO`. A fresh clone should be clean and contain `programs`, `robots` and `ros2_ws`. Clone the original repository directly only for a [temporary test](../guides/git.md#temporary-tests-only).

Now [open the Pi's project folder in VS Code](../guides/linux.md#find-the-project). Check that Explorer shows `programs`, `robots` and `ros2_ws`. From here on, **Edit** means opening the named file in this window and saving it on the Pi.

## 4. Configure the serial port and Docker

Read [setup_rpi.sh](../../ros2_ws/setup_rpi.sh) before running it. The script enables the Pi 5 UART, removes the serial console from that port, disables kernel SysRq and installs Docker if missing. It adds your account to the [Docker group, which grants root-level privileges](https://docs.docker.com/engine/install/linux-postinstall/). Back up existing settings. On a managed Pi, ask the administrator to review [manual UART setup](../ros2/rpi_setup.md) and Docker access.

From the project root on a dedicated Pi, run the script as your normal user with `sudo`.

```sh
sudo bash ros2_ws/setup_rpi.sh
```

[Docker's installer](https://get.docker.com/) may warn that Ubuntu 25.10 is deprecated. Look for **Setup complete** and a Docker Compose version. If the script exits with an error, resolve it before continuing. After successful setup, run `sudo reboot`. The SSH session will close.

## 5. Verify the Pi after reboot

[Reconnect to the Pi in VS Code](../guides/linux.md#find-the-project) as the same user. Open a new **Pi terminal** and run these checks.

```sh
cd ~/Project-NUEVO
ls -l /dev/ttyAMA0
cat /proc/cmdline
cat /proc/sys/kernel/sysrq
systemctl is-active docker
docker compose version
docker ps
```

- **Serial port** — `/dev/ttyAMA0` exists, normally in group `dialout`. The kernel command line should contain neither `console=serial0` nor `console=ttyAMA0`. If either remains, review the [UART settings](../ros2/rpi_setup.md#enable-uart-on-a-pi-5) before connecting the board.
- **SysRq** — The value is `0`. See [why the serial console matters](../guides/rpi_readonly_filesystem_fix.md).
- **Docker** — Expect `active`, a Compose version and a container list without a permission error. An empty list is fine. If Docker is inactive, run `sudo systemctl start docker`. For permission errors, check `id -nG` for `docker` and confirm you signed in again after setup.

## 6. Build without starting the bridge

On the **Pi host**, run the following from the project root. The first build downloads dependencies and can take several minutes.

```sh
docker compose -f ros2_ws/docker/docker-compose.rpi.yml build
docker image ls ros2-runtime:latest
docker compose -f ros2_ws/docker/docker-compose.rpi.yml ps -a
```

**Ready to continue** — The build finishes successfully and `ros2-runtime` appears with tag `latest`. On a fresh setup the last command lists no containers. Docker Engine is running. You'll start the bridge and dashboard together in Tutorial 4.

Run `sudo poweroff`. Wait for shutdown to finish and disconnect the standalone supply before fitting the Pi.

[Next tutorial · Connect the dashboard](04-dashboard.md) · [Troubleshooting](../ros2/troubleshooting.md)
