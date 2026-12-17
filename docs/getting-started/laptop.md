# Try NUEVO on a laptop

[All guides](../README.md) · [Have a robot already?](robot.md)

Run the same dashboard used on the robot, with a software model standing in for the Arduino. You need a browser, Python, Node.js with npm, and a copy of the project. You can leave Docker and ROS 2 for later.

## Prepare the laptop once

These commands use a macOS or Linux terminal, or a Linux shell in Windows Subsystem for Linux. A terminal is a window where you type commands. Open it in the folder containing this project's `README.md` and `nuevo_ui/`. If you downloaded a ZIP from GitHub, extract it first.

Check that the tools are installed. Each command should print a version. If one is missing, ask your instructor to install it before continuing.

```bash
python3 --version
node --version
npm --version
```

Use Python 3.11 or newer and a recent Node.js LTS release. From the project root, create an isolated Python environment, install the bridge and build the dashboard. An internet connection is required the first time.

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -e nuevo_ui/backend
(cd nuevo_ui/frontend && npm ci)
./nuevo_ui/scripts/build.sh
```

The last command builds the webpage and copies it into `nuevo_ui/backend/static/`. If the build fails, resolve the first error before continuing.

## Start a session

**Laptop terminal** · From the project root, start the mock bridge. Keep this window open.

```bash
NUEVO_MOCK=1 .venv/bin/python -m uvicorn nuevo_bridge.app:app --host 127.0.0.1 --port 8000
```

**Browser** · Open [the health page](http://127.0.0.1:8000/health). Look for `"mock_mode": true`. The simulated serial port can also report `serial_connected: true`. The mock flag tells you which source you are using.

1. Open [the dashboard](http://127.0.0.1:8000/). For a fresh local demo, sign in with the [default user account](../../nuevo_ui/README.md#initial-local-login). If this installation already has accounts, ask its owner for your login.
2. Find **Arduino → Uptime**. Record the number, wait five seconds and check it again. It should advance by about five seconds.
3. Leave the Arduino in **IDLE**. Refresh the browser. Does the timer restart? The mock controller runs in the terminal, so refreshing the webpage should leave the counter running.

**Stop** with Ctrl+C in the terminal. To return later, repeat only the start command. This demo listens on your laptop only. Do not expose default accounts on a shared network.

If the dashboard is blank, confirm that `nuevo_ui/backend/static/index.html` exists and the health page opens. If the port is in use, check for an existing session before starting another one.

**Next** · [See how uptime reaches the browser](../reference/architecture.md) or [connect to a physical robot](robot.md).
