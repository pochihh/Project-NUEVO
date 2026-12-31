# Identify your controller board

[Hardware overview](../README.md) · [Firmware](../../firmware/README.md)

Use the revision printed on the PCB. The firmware's [configuration file](../../firmware/arduino/src/config.h) currently sets `BOARD_REVISION` to `0` (unspecified), so a firmware version alone cannot identify a board.

| Revision | Status | Files and compatibility |
| --- | --- | --- |
| [C](rev-c/README.md) | Current design, submitted for assembly | Expected to retain the Rev. B feature set. Physical validation and confirmation of the firmware pairing are pending. |
| [B](rev-b/README.md) | Previous design | [Specifications](rev-b/SPECIFICATIONS.md), [archived Rev. B pin table](../../archive/hardware/nuevo-board/pin_table_rev_B.md) and [electrical drawings](../README.md) |
| A | Historical | [Archived Rev. A pin table](../../archive/hardware/nuevo-board/pin_table_rev_A.md) |

The [documentation archive](../../archive/README.md#hardware) preserves the original assignments for each older board. For the current sketch, compare [pins.h](../../firmware/arduino/src/pins.h) and the [encoder interrupt configuration](../../firmware/arduino/src/ISRScheduler.cpp) with the drawing for your PCB before connecting modules.

When documenting a working build, record the PCB marking, firmware version, Git commit, driver and power setup together.
