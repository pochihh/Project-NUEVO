# How the Mega firmware runs

[arduino.ino](../arduino/arduino.ino) wires the devices together, installs the interrupt handlers and registers periodic work. Start there to follow execution. [config.h](../arduino/src/config.h) holds the defaults and [pins.h](../arduino/src/pins.h) maps signals to the board.

## What runs when

| Context | Responsibility at the default rates |
| --- | --- |
| USART2 interrupts | Receive Pi bytes and transmit queued frames. The foreground loop decodes commands. |
| Encoder interrupts | Count edges and timestamp movement on each of four motors. |
| Timer1 at 800 Hz | Visit one DC motor per tick. Apply the last prepared output, capture feedback and request the next calculation. Each motor gets 200 Hz. |
| Timer3 at 10 kHz | Advance all four stepper pulse generators. |
| Foreground loop | Prioritize pending DC calculations and drain incoming bytes around batches of up to four scheduled tasks. Flush USB logs with spare time. |
| [Scheduler](../arduino/src/Scheduler.cpp) | Run feedback at 200 Hz, UART replies, safety and sensors at 100 Hz, and user outputs at 20 Hz. Lower priority work includes diagnostics and servo reconnection. |

Keep blocking calls, I²C and control calculations out of interrupts. Scheduled callbacks share one foreground loop, so a long callback can delay both motion calculations and command processing.

## Follow a command

1. [PiUart](../arduino/src/drivers/PiUart.cpp) buffers bytes. The [codec](../arduino/src/lib/tlvcodec.c) verifies the complete frame before dispatch.
2. [Commands](../arduino/src/modules/Commands.cpp) checks the payload and current state. [SystemManager](../arduino/src/SystemManager.cpp) controls state transitions and actuator permissions.
3. [Modules](../arduino/src/modules/) coordinate work across devices. [Drivers](../arduino/src/drivers/) operate the hardware.
4. [MessageCenter](../arduino/src/modules/MessageCenter.cpp) handles deferred work and builds replies and telemetry. [StatusReporter](../arduino/src/modules/StatusReporter.cpp) reports faults over USB.

[Subsystem guides](README.md) · [Build and upload](../README.md) · [Tests](../tests/README.md)
