# Plan a NUEVO build

[All guides](../README.md) · [Hardware files](../../hardware/README.md)

Start with the task your robot should perform. A bench controller, a rover and a gripper can share the same board without requiring the same peripherals.

| Goal | Start with | Add when needed |
| --- | --- | --- |
| Learn firmware and I/O | Mega 2560, USB cable and a compatible firmware test | Controller board, buttons and indicators |
| Inspect measurements in a browser | NUEVO board, Mega, Pi 5, storage, network and approved supply | A sensor supported by the firmware or Pi |
| Drive a rover | Controller stack, chassis, compatible motor drivers, motors, encoders and a way to disconnect motor power | Camera, range sensing or positioning |
| Operate a mechanism | Controller stack and an actuator with the appropriate driver and supply | Limit switches, feedback and a safe homing procedure |

This is a planning list. Check component ratings and the parts list for the exact build before ordering anything.

## Choose a board and driver

Read the revision printed on your board. Match it to the [board files](../../hardware/nuevo-board/README.md) and identify the [motor driver](../../hardware/motor-drivers/README.md). The current Rev. C design is awaiting physical verification. Use its own design files for assembly decisions. Older board drawings are labelled Rev. B.

## Assemble with an instructor

1. Disconnect all power. Check the board for damage, confirm header orientation and dry-fit the Mega and Pi. Verify connector clearance and insulation from the chassis.
2. With an instructor, check the supply polarity, fuse, switch, jumpers and voltage limits of every attached module. Record the safe shutdown and emergency disconnect procedure.
3. Keep motion hardware isolated for the first communication test. Follow the [instructor setup](../guides/instructors.md) to load the firmware and prepare the Pi.
4. Verify [live uptime in IDLE](robot.md) before adding peripherals. Shut down and remove power before changing wiring. Add one device at a time and verify it before proceeding.

<!-- Photo P3
![Side view of the Mega, board and Raspberry Pi showing header orientation and spacing](../images/controller-stack.jpg)
-->
<!-- Photo P4
![Disconnected supply connector, polarity marks, fuse, switch and power jumpers](../images/rev-c-power.jpg)
-->

## Adapt the reference robot

For a wheeled base, measure the wheel geometry and confirm the encoder direction before trusting distance estimates. For a different sensor position, update the [mounting offsets](../reference/coordinates.md). For an arm, identify the safe range and stop conditions of each joint before commanding it. Review [firmware safety states](../manual/MANUAL.md#9-safety-and-fault-handling) together before enabling any motion.
