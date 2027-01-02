# Linux and VS Code on the Raspberry Pi

[All tutorials](../README.md#tutorials) · [Pi setup](../tutorials/03-raspberry-pi.md) · [Dashboard](../tutorials/04-dashboard.md) · [Git](git.md)

**Goal** — Use VS Code on your laptop to edit files and run commands on the Pi. **SSH** is the connection between the two computers.

If you've connected before, [reopen the project](#find-the-project). For a first connection, keep the Pi's keyboard and display available until you can sign in from the laptop.

## Connect to the Pi

If SSH is already enabled, skip to the [connection test](#test-the-connection). Otherwise, sign in locally on the Pi and change any default password. On your private network, run these commands on the **Pi** to install and start the [SSH server](https://ubuntu.com/server/docs/how-to/security/openssh-server/).

```sh
sudo apt update
sudo apt install openssh-server
sudo systemctl enable --now ssh.service
systemctl is-active ssh.service
hostname -I
```

Expect `active` and a network address such as `192.168.1.42`.

### Test the connection

1. Join the same trusted network as the Pi. Open Terminal on macOS or Linux, or PowerShell on Windows.
2. Replace `robot` with your Pi username and `192.168.1.42` with its address. Run this on your **laptop**.

   ```sh
   ssh robot@192.168.1.42
   ```

3. At the first connection, verify the host key fingerprint with the Pi owner or the Pi's local console. For an ED25519 key, the console command is `ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub`. If it matches, type `yes`. A changed key deserves another check, especially after reimaging.
4. Enter your Pi password if prompted. The terminal hides the characters. Run `whoami` and `hostname`. Expect your Pi username and the Pi's name. Type `exit` to close this test session.

| If you see | What to check |
| --- | --- |
| `ssh` is unknown | Install an [SSH client](https://code.visualstudio.com/docs/remote/troubleshooting#_installing-a-supported-ssh-client) on the laptop. |
| Connection timed out | Check the Pi's address with `hostname -I` on its local console. Both devices must be able to reach each other on the network. |
| Permission denied | Check the username and password. If the Pi requires a key, [add the laptop's public key](https://ubuntu.com/server/docs/how-to/security/openssh-server/) to `~/.ssh/authorized_keys` on the Pi. Keep the private key on the laptop. |

## Connect with VS Code

1. On your **laptop**, install [Visual Studio Code](https://code.visualstudio.com/download). Open **Extensions** in the left sidebar, search for [Remote - SSH](https://marketplace.visualstudio.com/items?itemName=ms-vscode-remote.remote-ssh) by Microsoft and select **Install**.
2. Open **View → Command Palette**. Choose **Remote-SSH: Connect to Host…** and enter the same username and address you just tested, for example `robot@192.168.1.42`. Leave off the word `ssh`.
3. Choose **Linux** if asked for the remote platform. Enter your Pi password if prompted. The first connection can take a few minutes while VS Code installs its server on the Pi.
4. In the new window, look for **SSH** and the Pi's address or name in the lower-left corner. Choose **Terminal → New Terminal**. Run `hostname` and `whoami`. Check that both answers match the connection test.

This is your **Pi terminal**. On a new Pi, an empty Explorer is normal. Use this terminal to finish the [first boot checks](../tutorials/03-raspberry-pi.md#2-boot-and-sign-in) and [clone your fork](../tutorials/03-raspberry-pi.md#3-get-the-project-from-your-fork). If the project is already on the Pi, open it below.

If the connection test worked but VS Code cannot connect, check **View → Output** and select **Remote - SSH** from the list. See [Microsoft's connection guide](https://code.visualstudio.com/docs/remote/ssh#_connect-to-a-remote-host).

## Find the project

1. If needed, [reconnect with VS Code](#connect-with-vs-code) using the Pi's current address. Check the **SSH** indicator before opening a folder.
2. In that window choose **File → Open Folder…** and select `Project-NUEVO` in your Pi home folder. For user `robot` the full path is `/home/robot/Project-NUEVO`. On a prepared Pi, use the project folder your instructor provided.
3. Check that **Explorer** shows `programs`, `robots` and `ros2_ws` together. If you see only the contents of `programs`, reopen its parent folder.
4. Choose **Terminal → New Terminal**. Run the following commands one at a time.

```sh
pwd
ls
git status
```

`pwd` shows your current folder. Its path should end in `Project-NUEVO`. `ls` lists the files you see in Explorer. `git status` shows your branch and any changes in the Pi's copy.

## Edit a file

When a tutorial says **Edit `programs/main.py`**, open **programs → main.py** in Explorer. Edit the file and save with **Ctrl+S** on Windows or Linux, or **⌘S** on macOS. The dot on the tab disappears when the file is saved.

- **Check which copy you changed.** In a Pi terminal, run `git diff -- programs/main.py` to see saved changes to that file. Press **q** if a viewer opens. The laptop's separate clone stays unchanged.
- **Make a practice copy.** Open the example, choose **File → Save As…** and select the destination folder and filename from the tutorial. For example, save `programs/examples/06_state_machine.py` as `programs/light_game.py`. Check the new tab name before editing. If that file already exists, review it before replacing any work.
- **Rerun a program.** Press **Ctrl+C** in the Docker terminal and verify the robot has stopped. Edit and save in VS Code, then rerun the command in the same terminal. [Tutorial 5](../tutorials/05-first-ros2-program.md#4-make-button-1-say-hello) walks through this with a button.

## Know where commands run

| Tutorial wording | Where to work |
| --- | --- |
| **Edit** | Explorer in the VS Code window connected to the Pi. |
| **Pi terminal** or **Pi host** | A new terminal in that window. Use it for Git, setup and `docker compose`. |
| **Inside Docker** | After `./ros2_ws/docker/enter_ros2.sh rpi`, `pwd` initially shows `/ros2_ws`. Run `ros2` commands here. Type `exit` once to return to the Pi host. |

For [two terminals](operation.md#develop-with-two-terminals), choose **Terminal → New Terminal** again in the same window. Each new terminal starts on the Pi host. Enter Docker separately in each terminal that needs ROS 2.

### Moving between folders

- `cd ~/Project-NUEVO` takes you to the project folder. `~` means your home directory. `cd ..` takes you up one level.
- **Tab** completes a file name. **↑** recalls your last command. Linux distinguishes uppercase and lowercase.
- `ls -a ros2_ws/docker` also shows hidden files such as `.env` once you create them.
- If you see “No such file or directory”, check `pwd` and `ls` before trying again. Use `sudo` only for administrative steps that call for it.

## Leave a session

Save your files. Press **Ctrl+C** in the terminal to interrupt a command such as `ros2 topic echo`. Once the robot is secure and your programs have stopped, choose **File → Close Remote Connection**. The dashboard and bridge can keep running after you disconnect.

Before removing power, [secure the robot and shut down the Pi](operation.md#end-a-session). Closing a terminal is not a physical stop.
