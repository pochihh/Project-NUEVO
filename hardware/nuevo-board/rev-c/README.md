# NUEVO Board · Rev. C

[Open the EasyEDA Pro design](NUEVO%20Board%20Rev.C.eprj2) · [Compare board revisions](../README.md)

Rev. C is the current controller design. It has been sent for PCB assembly. It is intended to provide the same functions as Rev. B, including the Mega–Pi link, motor interfaces, sensing and user I/O. Physical testing is pending delivery.

<!-- Photo P2
![Populated Rev. C board from above with revision marking and connector labels visible](../../../docs/images/rev-c-top.jpg)
-->

## Available files

The native project above contains the editable design. The [Rev. B schematic and layout](../../README.md) describe the previous board. Rev. C PDF drawings, a verified bill of materials and assembly exports are pending. The [README artwork](../../../docs/images/nuevo.svg) illustrates the routing and is unsuitable for wiring or fabrication.

## First-board checks

Before recommending this revision for a classroom build, record the results of these checks with the actual component choices and firmware commit.

- Confirm assembly options, header orientation, connector clearance and fuse selection against the submitted design.
- Verify the power rails, temperature and Pi stability under the intended load.
- Verify serial communication, buttons, indicators, sensor readings and encoder direction.
- Confirm the stop and fault responses in a controlled setup before testing driven motion.

The [current motor driver](../../motor-drivers/README.md) is a separate commercial module. The planned custom dual H-bridge has its own development timeline.
