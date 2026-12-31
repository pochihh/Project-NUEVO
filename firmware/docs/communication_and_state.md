# Pi link and state

[Firmware guide](README.md) · [UART tests](../tests/README.md#on-the-mega)

The Pi uses **200000 baud, 8N1** on Mega TX2 (16) and RX2 (17) through the board's level shifter. [PiUart](../arduino/src/drivers/PiUart.cpp) owns USART2. Using Arduino `Serial2` in the same sketch would compete for its interrupt vectors. USB `Serial` is independent.

## Follow a command

1. The [codec](../arduino/src/lib/tlvcodec.c) checks the entire frame length, CRC and every TLV boundary before dispatch.
2. [Commands](../arduino/src/modules/Commands.cpp) checks the payload and current state. Payloads borrow the receive buffer, so copy values needed for deferred work.
3. [Modules](../arduino/src/modules/) coordinate work across devices. [Drivers](../arduino/src/drivers/) operate the hardware.
4. [MessageCenter](../arduino/src/modules/MessageCenter.cpp) handles deferred work and sends query replies first, then pending status changes, then rotating telemetry while the link is live.

The [wire format](../../docs/reference/protocol/TLV_Payloads.md) and [payload declarations](../arduino/src/messages/TLV_Payloads.h) define the data. Change type IDs in [TLV_TypeDefs.json](../../docs/reference/protocol/TLV_TypeDefs.json) and run the [generator](../../docs/reference/protocol/generate_tlv_types.py) to update both peers.

## Motion permissions

- Boot enters `IDLE`. A start command enters `RUNNING`. DC and stepper drive require `RUNNING` and a detected battery. Servos can also move in `IDLE`.
- Incoming TLVs refresh link liveness before command-specific checks. The default timeout is 500 ms. While running, loss of liveness triggers `ERROR`. Battery protection arms once the pack is detected and trips on loss, critical voltage or overvoltage.
- Stop disables actuators and returns to `IDLE`. Emergency stop disables actuators and enters `ESTOP`. Clear the cause before resetting to `IDLE` and starting again.

[SystemManager](../arduino/src/SystemManager.cpp) controls transitions and actuator permissions. [SafetyManager](../arduino/src/modules/SafetyManager.cpp) checks for faults. Restoring the link alone does not restart motion.

## Buffers and SRAM

The Mega has **8,192 bytes of SRAM**. The Arduino build summary counts global and static allocations. Stack frames, interrupts and runtime allocations share the remainder.

| Pi link storage | Purpose |
| --- | --- |
| 512-byte receive ring | 511 usable bytes, about 25.5 ms of continuous traffic while interrupts run and the foreground pauses |
| 320-byte receive frame | Maximum accepted size including the header. The decoder reads TLVs in place. |
| Two 256-byte transmit slots | Build directly in a free slot. The transmit interrupt releases it after handing off its final byte. |

One byte arrives every 50 µs at full rate. A larger ring cannot compensate for long periods with interrupts disabled. Check hardware overruns, framing errors and software drops separately during [loopback and load tests](../tests/README.md#on-the-mega).
