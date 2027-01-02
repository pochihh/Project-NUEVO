# Plan a NUEVO build

[All guides](../README.md) · [Hardware files](../../hardware/README.md)

Start with the task your robot should perform. A bench controller, a rover and a gripper can share the same board without requiring the same peripherals.

| Goal | Start with | Add when needed |
| --- | --- | --- |
| Learn firmware and I/O | Mega 2560, USB cable and a compatible firmware test | Controller board, buttons and indicators |
| Inspect measurements in a browser | NUEVO board, Mega, Pi 5, [microSD card and reader](../tutorials/03-raspberry-pi.md#1-prepare-the-microsd-card), network and approved supply | A sensor supported by the firmware or Pi |
| Drive a rover | Controller stack, chassis, compatible motor drivers, motors, encoders and a way to disconnect motor power | Camera, range sensing or positioning |
| Operate a mechanism | Controller stack and an actuator with the appropriate driver and supply | Limit switches, feedback and a safe homing procedure |

This is a planning list. Check component ratings and the parts list for the exact build before ordering anything.

## Choose a board and driver

Read the revision printed on your board. Match it to the [board files](../../hardware/nuevo-board/README.md) and identify the [motor driver](../../hardware/motor-drivers/README.md). For the current board, use the [Rev. C design and assembly checks](../../hardware/nuevo-board/rev-c/README.md).

## Assemble with an instructor

1. Disconnect all power. Check the board for damage, confirm header orientation and dry-fit the Mega and Pi. Verify connector clearance and insulation from the chassis.
2. Follow the [power checks](../tutorials/01-power.md) with your board’s schematic. The photos show Rev. B. Have an experienced builder confirm the supply, fuse, polarity and disconnect procedure.
3. [Test the Mega](../tutorials/02-arduino.md) before fitting the Pi. Then [set up the Pi](../tutorials/03-raspberry-pi.md) and [check live data](../tutorials/04-dashboard.md) with actuators isolated.
4. Add peripherals one at a time. Shut down and disconnect all power before changing wiring.

## Adapt the reference robot

For a wheeled base, measure the wheel geometry and confirm the encoder direction before trusting distance estimates. For a different sensor position, update the [mounting offsets](../reference/coordinates.md). For an arm, identify the safe range and stop conditions of each joint before commanding it. Review [firmware safety states](../manual/MANUAL.md#9-safety-and-fault-handling) together before enabling any motion.
