# NUEVO hardware

[Plan a build](../docs/getting-started/build.md) · [Identify a board](nuevo-board/README.md) · [Prepare the Pi](../docs/guides/instructors.md)

The controller board connects a Mega 2560 to a Pi 5 and routes power and signals to interchangeable motor drivers, sensors and user controls. The Mega runs the control loops. The Pi communicates with it over a serial link and runs the dashboard and ROS 2 software.

| I need… | Where to look |
| --- | --- |
| Current design | [Rev. C editable EasyEDA project and verification status](nuevo-board/rev-c/README.md) |
| Previous board | [Rev. B guide](nuevo-board/rev-b/README.md) · [Specifications](nuevo-board/rev-b/SPECIFICATIONS.md) · [Schematic](nuevo-board/rev-b/schematic/SCH_Schematic1_2026-02-13.pdf) · [Layout](nuevo-board/rev-b/layout/PCB_PCB1_1_2026-02-13.pdf) |
| DC motor interface | [External dual H-bridge modules](motor-drivers/README.md) |
| Mounting and fit | [STEP assembly and limitations](mechanical/README.md) |
| Component specifications | [Vendor datasheets](datasheets/) |

## Before ordering or wiring

Check the printed revision, driver model, fuse and supply together. A connector that fits does not establish the correct polarity or voltage. Use an instructor-reviewed configuration and disconnect power before changing a connection. The component datasheets describe individual parts. Ratings for a complete build depend on every device connected to each rail.

The [board and firmware manual](../docs/manual/MANUAL.md) describes the Rev. B hardware. For a new robot, begin with the [build checklist](../docs/getting-started/build.md).
