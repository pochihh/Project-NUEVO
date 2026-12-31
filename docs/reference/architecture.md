# How a reading reaches your code

[Learning roadmap](../README.md) · [First connection](../getting-started/robot.md)

The control board joins two computers with different jobs. An Arduino Mega 2560 runs the **firmware**, the program that reads hardware and updates actuators on a schedule. A Raspberry Pi 5 runs the **bridge**, a program that translates between the board, the browser and ROS 2.

![The Arduino and Pi share a serial link. The bridge on the Pi serves the dashboard and ROS 2 applications.](../images/architecture.svg)

## Trace uptime from the source

1. **Measure.** In [MessageCenter.cpp](../../firmware/arduino/src/modules/MessageCenter.cpp), find `sendSysState()`. The Mega assigns `millis()` to `payload.uptimeMs`. That value counts milliseconds since the firmware started.
2. **Transmit.** The Mega sends `SYS_STATE` over a UART serial connection. Each TLV record identifies the **type** of measurement, its **length** in bytes and its **value**. The [protocol](COMMUNICATION_PROTOCOL.md) explains how records fit in a frame.
3. **Decode.** The [message router](../../nuevo_ui/backend/nuevo_bridge/message_router.py) decodes the status once. The browser receives a WebSocket message, and the [Arduino panel](../../nuevo_ui/frontend/src/components/ArduinoSystemSection.tsx) formats the counter as elapsed time.
4. **Publish.** In ROS 2 mode, [the converter](../../ros2_ws/src/bridge/bridge/ros_conversions.py) maps `uptimeMs` to `uptime_ms` in the [SystemState message](../../ros2_ws/src/bridge_interfaces/msg/SystemState.msg). The [bridge node](../../ros2_ws/src/bridge/bridge/bridge_node.py) publishes it on `/sys_state`.

5. **Read.** The [student program](../../programs/main.py) prints `robot.system.uptime_ms` from the latest status received on `/sys_state`.

A browser refresh reconnects a viewer. A Mega reset restarts the counter. In the [laptop demo](../getting-started/laptop.md), a simulated controller generates the readings instead.

## Where to make a change

| You want to… | Start with |
| --- | --- |
| Change how an encoder is read | [Encoder interrupts](../../firmware/docs/motion_control.md#encoder-interrupts) |
| Add a field to a message | [Protocol update workflow](DESIGN_GUIDELINES.md#7-protocol-change-workflow) |
| Display another reading | [Web UI](../../nuevo_ui/README.md) |
| Make decisions using readings | [Robot API](../../ros2_ws/src/robot/README.md) |
| Add a camera or other Pi sensor | [Vision](../../ros2_ws/src/vision/README.md) or [sensors](../../ros2_ws/src/sensors/) |

A **topic** carries a stream such as successive status messages. A **service** accepts a request and returns a result, such as whether a state transition succeeded. The [ROS 2 wrapper](../ros2/bridge_runtime.md) exposes both while the shared bridge owns the serial port.
