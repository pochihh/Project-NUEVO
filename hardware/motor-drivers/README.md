# DC motor drivers

[Hardware overview](../README.md) · [Rev. B motor interface](../nuevo-board/rev-b/SPECIFICATIONS.md) · [Motor control in firmware](../../firmware/docs/motion_control.md)

An H-bridge lets a controller drive a DC motor in either direction. The reference configuration uses two commercially available dual-channel modules for up to four motors. Each motor's encoder sends position feedback to the controller so the Mega can regulate motion.

<!-- Photo P5
![An installed commercial dual H-bridge with both ends of the motor and encoder wiring visible](../../docs/images/motor-encoder.jpg)
-->

## Identify the installed module

The Rev. B parts list identifies the commercial module by Amazon item code `B074TH1719`. Confirm the actual board markings, connector pin order and manufacturer ratings before selecting a replacement. Check the maximum supply voltage and motor stall current against the driver, wiring, protection and supply with an instructor.

With power disconnected, trace one channel from its control signals to the driver, the motor leads from the driver to the motor, and the encoder cable back to the controller. Label the same channel at each end. Verify directions and the stop method before operating under load.

## Planned custom driver

A custom dual H-bridge PCB is planned as an additional option. Its design, ratings and compatibility have yet to be verified. The commercial modules remain the reference configuration.
