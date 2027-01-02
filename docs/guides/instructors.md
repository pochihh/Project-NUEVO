# Prepare a shared robot

[Documentation](../README.md) · [Parts and assembly](../getting-started/build.md) · [Daily operation](operation.md)

Use this checklist when setting up a robot for the first time. For a session without electronics, start with the [laptop demo](../getting-started/laptop.md).

## Before students connect

1. Record the [board revision](../../hardware/nuevo-board/README.md), driver models, power arrangement, firmware version and software commit. Choose one operator and identify the physical disconnect.
2. Follow [Tutorial 1](../tutorials/01-power.md) for the initial power and servo rail checks. Keep the Pi disconnected through the [Arduino bench tests](../tutorials/02-arduino.md). Confirm that the production sketch is back on the Mega.
3. For an existing build, check its configuration and prior test results before repeating any uploads or administrator changes.

## Configure the Pi once

[Prepare the Pi](../tutorials/03-raspberry-pi.md) on a trusted network. Review the setup script’s boot and access changes with the administrator. Then [connect the dashboard](../tutorials/04-dashboard.md) and verify increasing Mega uptime in IDLE. Change the initial account passwords before sharing access.

Give each user the Pi address and a login. For a first session, use the [read-only check](../getting-started/robot.md) followed by [the first ROS 2 program](../tutorials/05-first-ros2-program.md). Explain who may start or stop the shared runtime.

## Introduce motion deliberately

1. Pick one operator. Check that nobody else is issuing commands and locate the physical power disconnect. Explain the difference between stopping a terminal command, stopping the robot and removing actuator power.
2. Review [fault handling](../manual/MANUAL.md#9-safety-and-fault-handling), the [robot profile](../../robots/README.md) and the actual [student program](../../programs/main.py). The supplied starter only prints uptime. Any program calling `robot.system.start()` requests RUNNING.
3. Start with a read-only topic. Review [buttons and LEDs](../../programs/examples/02_buttons_leds.py) before trying any movement. Rehearse [button 1 to start and Ctrl+C to interrupt](../tutorials/06-wheels.md#5-make-both-wheels-agree) on supports before a floor run. Example 09 adds a button 2 check inside its steering loop. The single-motor and actuator bench checks (04, 05 and 12) can move on launch.
4. Introduce [LiDAR](lidar.md), [camera](../../ros2_ws/host_camera/README.md) and [positioning](../../ros2_ws/src/global_gps/README.md) individually. End with a [safe shutdown](operation.md#end-a-session).
