# Pi link and state

The Pi uses **200000 baud, 8N1** on Mega TX2 (16) and RX2 (17) through the board's level shifter. [PiUart](../arduino/src/drivers/PiUart.cpp) owns USART2. Using Arduino `Serial2` in the same sketch would compete for its interrupt vectors. USB `Serial` is independent.

[MessageCenter](../arduino/src/modules/MessageCenter.cpp) sends query replies first, then pending status changes, then rotating telemetry while the link is live. The codec checks frame length, CRC and every TLV boundary before [Commands](../arduino/src/modules/Commands.cpp) handles any command. Payloads borrow the receive buffer for the duration of dispatch. Copy values needed for deferred work.

## Motion permissions

- Boot enters `IDLE`. A start command enters `RUNNING`. DC and stepper drive require `RUNNING` and a detected battery. Servos can also move in `IDLE`.
- Incoming TLVs refresh link liveness before command-specific checks. The default timeout is 500 ms. While running, loss of liveness triggers `ERROR`. Battery protection arms once the pack is detected and trips on loss, critical voltage or overvoltage.
- Stop disables actuators and returns to `IDLE`. Emergency stop disables actuators and enters `ESTOP`. Clear the cause before resetting to `IDLE` and starting again.

See [SystemManager](../arduino/src/SystemManager.cpp) and [SafetyManager](../arduino/src/modules/SafetyManager.cpp) for the actual gates. The [wire format](../../tlv_protocol/TLV_Payloads.md) and [payload declarations](../arduino/src/messages/TLV_Payloads.h) define the data. Change type IDs in [TLV_TypeDefs.json](../../tlv_protocol/TLV_TypeDefs.json) and run the [generator](../../tlv_protocol/generate_tlv_types.py) to update both peers.
