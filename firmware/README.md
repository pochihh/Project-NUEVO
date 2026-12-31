# NUEVO firmware for Arduino Mega 2560

The Mega controls motors, reads sensors and exchanges TLV frames with the Raspberry Pi. The sketch includes its device libraries. Arduino AVR Boards supplies the core, Wire, SPI and EEPROM. No Library Manager installs or compiler changes are required.

## Verify and upload

1. Open [arduino/arduino.ino](arduino/arduino.ino) in Arduino IDE. Keep the adjacent `src` folder with the sketch.
2. Under **Arduino AVR Boards**, select **Arduino Mega or Mega 2560** with the **ATmega2560** processor. Click **Verify**.
3. Before applying motor power, check the [PCB revision](../hardware/nuevo-board/README.md), [pin map](arduino/src/pins.h) and [battery profile](arduino/src/config.h). The defaults assume a 10-cell NiMH pack, enable the servo controller and leave the IMU off.
4. Select the Mega's USB port and click **Upload**. Open Serial Monitor at **115200 baud** and check for `IDLE` and the startup summary.

The Pi link uses its own USART2 interrupts and buffers. Leave the Arduino serial buffer sizes at their defaults. An old `platform.local.txt` override still costs USB serial memory but has no effect on the Pi link.

[Firmware guide](docs/README.md) · [Board revisions and pin tables](../hardware/nuevo-board/README.md) · [Bench and host tests](tests/README.md) · [Library notices](arduino/src/lib/NOTICES.md)
