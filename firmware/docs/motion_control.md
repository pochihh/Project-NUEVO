# Motion control

[Firmware guide](README.md) · [Motion permissions](communication_and_state.md#motion-permissions)

- **DC motors.** [DCMotorBringup](../arduino/src/modules/DCMotorBringup.cpp) binds pins and encoders. [DCMotor](../arduino/src/drivers/DCMotor.cpp) supports direct PWM, velocity, position and homing. Position control feeds a velocity setpoint into the velocity controller, which produces PWM.
- **Timing.** [MotorControlCoordinator](../arduino/src/modules/MotorControlCoordinator.cpp) links Timer1 to foreground calculations. If the next output misses its slot, the interrupt reuses the last output and records the miss. Keep the slot frequency equal to the per-motor rate times four when changing timing. The current pin map uses Timers 2 and 4 for DC PWM.
- **Steppers.** [StepperManager](../arduino/src/modules/StepperManager.cpp) configures Timer3 and runs each [StepperMotor](../arduino/src/drivers/StepperMotor.cpp) on every tick. Check limit pin assignments and polarity before homing.
- **Servos.** [ServoController](../arduino/src/drivers/ServoController.cpp) drives the PCA9685. Commands queue channel updates for the foreground loop. Servo movement is possible in `IDLE`.
- **Odometry.** [RobotKinematics](../arduino/src/modules/RobotKinematics.cpp) uses signed wheel counts and velocities. Check encoder direction and resolution before tuning wheel diameter or spacing. Reseed the odometry baseline after a wheel counter reset to avoid a false jump.

Use the [bench sketches](../tests/README.md) with the wheels lifted and mechanisms secured.

## Encoder interrupts

[ISRScheduler](../arduino/src/ISRScheduler.cpp) attaches external interrupts for M1 and M2. M3 and M4 use pin-change groups on ports K and B. Moving either pair requires checking the interrupt mask and vector as well as [pins.h](../arduino/src/pins.h).

[EncoderCounter](../arduino/src/modules/EncoderCounter.cpp) compares consecutive A/B states in 4× mode and ignores invalid two-bit jumps. In 2× mode only A transitions contribute. Velocity calculations read the count and last valid edge time together.

`ENCODER_PPR` in [config.h](../arduino/src/config.h) is the **4× count per revolution**. Turn one shaft by hand with [test_encoder](../tests/test_encoder/test_encoder.ino). Expect 1,440 counts per revolution in 4× mode or 720 in 2× mode with the default encoder. Check the sign before powering a closed loop. Motor output, encoder and odometry directions are separate settings.
