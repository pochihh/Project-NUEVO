# How the Mega firmware runs

[Build and upload](../README.md) · [Bench and host tests](../tests/README.md) · [Board revisions and pin tables](../../hardware/nuevo-board/README.md)

Start in [arduino.ino](../arduino/arduino.ino). Its `setup()` initializes devices and registers periodic tasks. Its `loop()` prioritizes motor calculations and incoming Pi data, runs up to four scheduled tasks per pass and flushes USB logs when time permits.

Use [config.h](../arduino/src/config.h) for operating defaults and [pins.h](../arduino/src/pins.h) for the pin assignments compiled into the sketch.

## Where to make a change

| Area | Guide |
| --- | --- |
| Pi commands, telemetry, safety and SRAM | [Communication and state](communication_and_state.md) |
| Motors, encoder counts, servos and odometry | [Motion control](motion_control.md) |
| Voltage readings, IMU and calibration | [Sensors and I²C](sensors_and_i2c.md) |

## Timing

| Context | Default behavior |
| --- | --- |
| USART2 and encoder interrupts | Move serial bytes and capture encoder edges as they arrive. |
| Timer1 at 800 Hz | Visit one DC motor per tick. Apply its prepared output, capture feedback and request a new calculation. Each motor gets 200 Hz. |
| Timer3 at 10 kHz | Advance all four stepper pulse generators. |
| [Foreground scheduler](../arduino/src/Scheduler.cpp) | Refresh motor feedback at 200 Hz, handle replies, safety and sensors at 100 Hz, and update user outputs at 20 Hz. |

Keep I²C, packet decoding and motor calculations in the foreground. A slow callback can delay the next command or motor calculation. [StatusReporter](../arduino/src/modules/StatusReporter.cpp) reports timing faults over USB.
