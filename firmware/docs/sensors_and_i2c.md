# Sensors and I²C

[Firmware guide](README.md) · [Bench tests](../tests/README.md#on-the-mega)

[SensorManager](../arduino/src/modules/SensorManager.cpp) starts the shared Wire bus and samples the battery, 5 V and servo rails every tenth sensor tick. Check the divider ratios and battery type in [config.h](../arduino/src/config.h) against the board and pack before relying on the readings.

The optional [IMU](../arduino/src/drivers/IMUDriver.cpp) alternates acquisition and fusion on successive sensor ticks. [PersistentStorage](../arduino/src/modules/PersistentStorage.cpp) keeps magnetometer calibration in EEPROM. A missing or incompatible storage header initializes a fresh layout. Runtime PID and geometry changes are lost on reboot.

The PCA9685 and IMU share SDA/SCL. Keep I²C work in the foreground, respect the clock settings for each device and retain the Wire timeout. Use [test_i2c_scanner](../tests/test_i2c_scanner/test_i2c_scanner.ino) to check addresses and [test_voltage](../tests/test_voltage/test_voltage.ino) to compare rail readings with a meter.
