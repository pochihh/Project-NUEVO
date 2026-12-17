# Firmware guide

Start with [building and uploading](../README.md) or the [runtime overview](architecture.md).

| To work on | Start here |
| --- | --- |
| Commands, safety and telemetry | [Pi link and state](communication_and_state.md) |
| DC motors, steppers, servos and odometry | [Motion control](motion_control.md) |
| Counts, direction or missed encoder edges | [Encoder interrupts](encoder_ISR.md) |
| Voltage, IMU and calibration | [Sensors and I²C](sensors_and_i2c.md) |
| Serial throughput, timing or SRAM | [Resource limits](technical_notes.md) and [tests](../tests/README.md) |

Use [pins.h](../arduino/src/pins.h) for the compiled mapping. The [Rev. A](pin_table_rev_A.md) and [Rev. B](pin_table_rev_B.md) tables describe specific boards. Check the [PCB marking](../../hardware/nuevo-board/README.md) before wiring.
