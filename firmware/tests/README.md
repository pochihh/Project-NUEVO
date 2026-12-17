# Firmware tests

## On a computer

Run these from the repository root with a C and C++ compiler. They exercise the production codec and the USART2 interrupt handlers with simulated registers.

```sh
cc -std=c11 -Wall -Wextra -Werror firmware/tests/test_tlvcodec_host/test_tlvcodec_host.c \
  firmware/arduino/src/lib/tlvcodec.c -o /tmp/nuevo-codec && /tmp/nuevo-codec
c++ -std=c++11 -Wall -Wextra -Werror -Ifirmware/tests/test_uart_host \
  firmware/tests/test_uart_host/test_uart_host.cpp firmware/arduino/src/drivers/PiUart.cpp \
  -o /tmp/nuevo-uart && /tmp/nuevo-uart
```

## On the Mega

Open the matching `.ino` in Arduino IDE and use the [Mega build steps](../README.md). The test folders use relative `src` links to the production sources, so preserve symlinks when checking out the repository. Use Serial Monitor at **115200 baud**. Each upload replaces the running firmware. Restore [arduino.ino](../arduino/arduino.ino) afterwards.

**Secure mechanisms and lift the wheels first.** These sketches can operate hardware independently of production safety checks. The PWM test starts driving automatically.

| Sketch | Check |
| --- | --- |
| [test_uart_loop_drain](test_uart_loop_drain/test_uart_loop_drain.ino) | Disconnect the Pi, jumper Mega TX2 to RX2 (16 to 17) and reset. Expect `PASS` after 32 rounds of 511 bytes. Remove the jumper before reconnecting the Pi. |
| [test_uart_rx_10khz](test_uart_rx_10khz/test_uart_rx_10khz.ino) | Stream data from the Pi at 200000 baud with the idle stepper timer running. Compare byte counts and check for zero drops, overruns and framing errors. |
| [test_uart_tlv](test_uart_tlv/test_uart_tlv.ino) | Send valid v4 frames and expect `SYS_STATE` replies. A diagnostics request also returns `SYS_DIAG_RSP`. This sketch does not run actuator commands. |
| `test_encoder`, `test_dc_motor_pwm`, `test_dc_motor_pid`, `test_current_sensing` | Check signs by hand before applying power. In the PID test, `g` starts all four motors and `s` stops them. |
| `test_stepper`, `test_servo`, `test_user_io` | Use the serial menus to exercise attached devices. |
| `test_voltage`, `test_i2c_scanner` | Check rail readings and device addresses. |
| `test_eeprom` | `d` dumps storage and `v` verifies the test values. **`w` overwrites calibration and `r` resets storage.** |
| `test_scheduler`, `test_debug_log` | Check scheduling and logging on the Mega. |

Host simulations cannot measure interrupt latency, electrical integrity or timing under motor load.
