# Check the Pi–Mega UART link

For a routine check, follow [Connect to an assembled robot](../getting-started/robot.md). Keep actuator power isolated. With the production sketch and bridge running, verify that the dashboard shows `IDLE`, mock mode is off and Mega uptime keeps increasing.

## Connection

The reference Pi 5 uses [`/dev/ttyAMA0`](rpi_setup.md) at **200000 baud, 8N1**. The Mega uses [USART2](../../firmware/docs/communication_and_state.md) for TLV v4 with CRC enabled. USB Serial Monitor uses **115200 baud**.

| Pi 5 | Board connection | Mega 2560 |
| --- | --- | --- |
| GPIO14 (TX) | 3.3 V to 5 V level shifter | Pin 17 (RX2) |
| GPIO15 (RX) | 5 V to 3.3 V level shifter | Pin 16 (TX2) |
| GND | Common ground | GND |

Only one process should own the Pi serial port. The [legacy test script](../../ros2_ws/tests/test_uart_arduino.py) expects an older baud rate and `SYS_STATUS`. Use the current bridge for v4 checks. Changing the script's baud rate alone cannot update its message format.

## Isolate a fault

1. **Port unavailable.** Check the [Pi UART setup](rpi_setup.md), serial console and competing processes.
2. **Port open, uptime frozen.** With power disconnected, check TX/RX crossover, common ground and level shifting. Confirm the baud rate on both ends.
3. **Intermittent errors.** Compare successive `SYS_DIAG_RSP` counters and check USB fault reports. Distinguish framing errors and hardware overruns from [buffer drops](../../firmware/docs/communication_and_state.md#buffers-and-sram).
4. **Suspected Mega fault.** Use the [standalone bench sketches](../../firmware/tests/README.md#on-the-mega) for loopback, receive load and TLV replies. Disconnect the Pi before installing a loopback jumper. Remove the jumper before reconnecting the Pi.

After bench tests, restore the [production sketch](../../firmware/README.md) and repeat the stationary connection check.
