# Identify your controller board

[Hardware overview](../README.md) · [Firmware](../../firmware/README.md)

Use the revision printed on the PCB. The firmware's [configuration file](../../firmware/arduino/src/config.h) currently sets `BOARD_REVISION` to `0` (unspecified), so a firmware version alone cannot identify a board.

| Revision | Status | Files and compatibility |
| --- | --- | --- |
| [C](rev-c/README.md) | Current design, submitted for assembly | Expected to retain the Rev. B feature set. Physical validation and confirmation of the firmware pairing are pending. |
| [B](rev-b/README.md) | Previous design | [Specifications](rev-b/SPECIFICATIONS.md), [pin assignments](../../firmware/docs/pin_table_rev_B.md) and [electrical drawings](../README.md) |
| A | Historical | [Original pin table](../../firmware/docs/pin_table_rev_A.md) |

The current sketch declares firmware 0.9.9 and protocol version 4.0. When documenting a working build, record the PCB marking, firmware version, Git commit, driver and power setup together. Inspect the [firmware pin map](../../firmware/arduino/src/pins.h) against the correct drawing before connecting modules.
