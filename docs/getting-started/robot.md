# Connect to an assembled robot

[All guides](../README.md) · [First-time setup for instructors](../guides/instructors.md)

Your goal is to see fresh data from the Mega while the robot remains stationary. Ask the person who prepared it for the Pi's hostname or IP address and a dashboard account. For the optional ROS 2 step you also need terminal access to the Pi.

## Check before connecting

Have an instructor inspect the power setup, secure the robot and isolate actuator power using the procedure for your hardware. Locate the physical power disconnect. Confirm that no motion program is running and that nobody else is commanding the robot. Leave **Start**, **Reset** and motor controls alone.

If the Pi has not been configured or the controller revision is uncertain, pause here and use the [build checklist](build.md).

Have the operator [check or start the bridge](../guides/operation.md#start-or-inspect-the-bridge) after boot. Startup is manual by default.

## Watch the Mega

1. **Laptop browser** · On the same trusted network as the Pi, open `http://<pi-address>:8000/health`. Replace `<pi-address>` with the address you were given, without the angle brackets.
2. Check for `mock_mode: false` and `serial_connected: true`. For the ROS 2 exercise, also check for `ros2_mode: true`.
3. Open `http://<pi-address>:8000/` and sign in. In **Arduino**, check that the state is **IDLE**. If you see **RUNNING**, **ERROR** or **ESTOP**, stop and ask the instructor to investigate before proceeding.
4. Watch **Uptime** for several seconds. The changing value is evidence that new telemetry is arriving. A reachable web server or an open serial port alone cannot tell you this.

<!-- Screenshot S1
![Arduino panel showing IDLE and an increasing uptime counter](../images/ui-idle.png)
-->

## Read your first ROS 2 topic

ROS 2 lets programs called **nodes** exchange messages. A **topic** is a named stream of messages. The bridge publishes the Mega's status on `/sys_state`. You can listen without sending a command.

**Pi terminal** · [Connect with VS Code Remote - SSH](../guides/linux.md#connect-to-the-pi) and [open the project folder on the Pi](../guides/linux.md#find-the-project). Choose **Terminal → New Terminal**. With the prepared Pi runtime running, enter its Docker container, the environment that holds ROS 2 and the project's packages.

```bash
./ros2_ws/docker/enter_ros2.sh rpi
```

**Inside Docker** · Find `/bridge` and listen to the counter.

```bash
ros2 node list
ros2 topic echo /sys_state bridge_interfaces/msg/SystemState --field uptime_ms
```

Expect successive increasing numbers. A difference of 1,000 means one second passed. Compare the change with the browser display over the same interval. Different refresh times can give slightly different readings.

Press Ctrl+C to stop listening. Type `exit` to leave the container. This leaves the shared bridge running. Follow the [shutdown procedure](../guides/operation.md#end-a-session) if you are responsible for the robot.

## Start developing

Continue with [Tutorial 5](../tutorials/05-first-ros2-program.md) to make the robot respond to a button press. When you add sensors, use the [two-terminal workflow](../guides/operation.md#develop-with-two-terminals) to keep them running while you edit and rerun your program.

## When a check fails

| Symptom | Check next |
| --- | --- |
| No health page | Confirm the Pi address, network and [runtime status](../guides/operation.md). |
| `mock_mode` is true | You are viewing simulation. Check the address and ask which bridge is running. |
| Serial port closed or uptime frozen | Check Mega power and [UART setup](../ros2/rpi_setup.md). Have the instructor check the serial console and competing bridge processes. |
| Browser works but no `/bridge` | Check `ros2_mode` and make sure the terminal is inside the Pi container. |

[Follow the message path](../reference/architecture.md) · [Motion precautions](../guides/instructors.md#introduce-motion-deliberately)

<!-- Photo P6
![Rev. C user buttons and indicators with their board labels visible](../images/rev-c-controls.jpg)
-->
