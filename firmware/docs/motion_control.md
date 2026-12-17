# Motion control

- **DC motors.** [DCMotorBringup](../arduino/src/modules/DCMotorBringup.cpp) binds pins and encoders. [DCMotor](../arduino/src/drivers/DCMotor.cpp) supports direct PWM, velocity, position and homing. Position control feeds a velocity setpoint into the velocity controller, which produces PWM.
- **Timing.** [MotorControlCoordinator](../arduino/src/modules/MotorControlCoordinator.cpp) links Timer1 to foreground calculations. If the next output misses its slot, the interrupt reuses the last output and records the miss. Keep the slot frequency equal to the per-motor rate times four when changing timing. The current pin map uses Timers 2 and 4 for DC PWM.
- **Steppers.** [StepperManager](../arduino/src/modules/StepperManager.cpp) configures Timer3 and runs each [StepperMotor](../arduino/src/drivers/StepperMotor.cpp) on every tick. Check limit pin assignments and polarity before homing.
- **Servos.** [ServoController](../arduino/src/drivers/ServoController.cpp) drives the PCA9685. Commands queue channel updates for the foreground loop. Servo movement is possible in `IDLE`.
- **Odometry.** [RobotKinematics](../arduino/src/modules/RobotKinematics.cpp) uses signed wheel counts and velocities. Check [encoder direction and resolution](encoder_ISR.md) before tuning wheel diameter or spacing. Reseed the odometry baseline after a wheel counter reset to avoid a false jump.

Use the [bench sketches](../tests/README.md) with the wheels lifted and mechanisms secured.
