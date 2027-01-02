# Project NUEVO

**An integrated robotics platform for building, programming and testing autonomous robots.**

NUEVO combines a custom controller PCB, Arduino firmware, an interactive web dashboard and ROS 2. Run the same Python program in simulation and on your robot.

![NUEVO](docs/images/NUEVO.png)

[Tutorials](#tutorials) · [Laptop simulator](docs/getting-started/laptop.md) · [Examples](programs/examples/README.md) · [Robot API](docs/reference/robot-api.md) · [Showcase](#showcase) · [Documentation](docs/README.md)

## One board for the whole robot

The NUEVO controller connects an Arduino Mega 2560 and a Raspberry Pi 5 on a single PCB.

![Controller assembly with power, stepper sockets and servos across the top, the Pi at lower left, the Mega underneath and DC motor drivers on the right.](docs/images/controller.png)

- **Power** — Onboard power distribution, battery monitoring and adjustable servo voltage.
- **Motion** — 4 DC motors with quadrature encoders (two dual H-bridges), 4 stepper driver sockets and 16 servo channels (PCA9685).
- **Controls** — 10 buttons, 5 LEDs and an addressable RGB LED. Buttons 3–10 share inputs with 8 limit switches.
- **Qwiic sensors** — Separate I²C buses with 4 ports on the Mega and 2 on the Pi.
- **Expansion** — Raspberry Pi 40-pin GPIO header, Arduino digital pins D13 and D31, and analog inputs A7–A13.

[Rev. C PCB design](hardware/nuevo-board/rev-c/README.md) · [3D assembly](hardware/mechanical/README.md)

## Interactive web dashboard

The dashboard mirrors the PCB layout. Press a button on the board and watch it light up in the same spot on screen.

![NUEVO dashboard with the power and stepper panels at the top, Pi and Arduino status at lower left, buttons in the center and motor channels on the right.](docs/images/dashboard.png)

- **Live board checks** — Watch buttons and limit switches change, toggle LEDs and check battery and servo voltages.
- **Actuator control** — Set motor speeds, move steppers and adjust servo angles from your browser.
- **Motor tuning** — Adjust PID gains, plot speed and PWM output, and save measurements as CSV.
- **Navigation** — See the robot’s path, [LiDAR scans](docs/guides/lidar.md#see-the-scan-on-the-dashboard) and tracked obstacles on a live map.

## Integrated firmware, ROS 2 and simulation

![The Raspberry Pi runs the ROS 2 robot, sensor, vision and bridge nodes. The bridge connects the browser dashboard to the Arduino Mega firmware, which controls the board’s motors and I/O.](docs/images/system_architecture.png)

- **Motor control** — The [Mega firmware](firmware/README.md) reads encoders and controls wheel speed and position. Build it with default Arduino IDE settings.
- **ROS 2** — The [Pi bridge](docs/reference/architecture.md) sends commands to the Mega and shares live readings with Python and the dashboard.
- **Python programming** — Use the [Robot API](docs/reference/robot-api.md) in [main.py](programs/main.py) to drive, follow paths and navigate with LiDAR.
- **Simulation** — Use the same [robot profile](robots/README.md) in the [laptop simulator](docs/getting-started/laptop.md) and [MuJoCo on Linux](simulation/mujoco/README.md). [Supported peripherals](programs/examples/README.md) vary by simulator.

## Tutorials

Already have an assembled robot? Start with the [connection guide](docs/getting-started/robot.md). No hardware yet? Try the [laptop simulator](docs/getting-started/laptop.md).

| Tutorial | Goal |
| --- | --- |
| [1. Check board power](docs/tutorials/01-power.md) | Verify the rails and set servo voltage before fitting either computer. |
| [2. Test the Arduino](docs/tutorials/02-arduino.md) | Test LEDs, buttons, encoders and actuators without the Pi. |
| [3. Set up the Raspberry Pi](docs/tutorials/03-raspberry-pi.md) | Verify the serial port and build the ROS 2 image. |
| [4. Connect the dashboard](docs/tutorials/04-dashboard.md) | Inspect live telemetry and a motor plot. |
| [5. Your first ROS 2 program](docs/tutorials/05-first-ros2-program.md) | Make a button on the board say hello on your laptop. |
| [6. Which way is forward?](docs/tutorials/06-wheels.md) | Fit the wheels, measure the robot and check each motor. |
| [7. Drive to a tape mark](docs/tutorials/07-first-drive.md) | Check distance and turns against the robot's own estimate. |
| [8. Give the robot a memory](docs/tutorials/08-state-machines.md) | Use an LED to trace a state machine and learn how the start button works. |
| [9. Follow a route](docs/tutorials/09-navigation.md) | Start and cancel a route, then try navigation with optional LiDAR. |
| [10. Drive to a station and wave](docs/tutorials/10-station-signal.md) | Combine a start signal, wheel motion and a servo arm. |

Browse [13 runnable examples](programs/examples/README.md) and check which ones move hardware before running them.

## Explore the project

| Component | What you’ll find |
| --- | --- |
| [Hardware](hardware/README.md) | PCB designs, schematics, motor drivers and CAD files |
| [Firmware](firmware/README.md) | Mega sketch, control loops and bench tests |
| [Serial protocol](docs/reference/protocol/README.md) | Mega–Pi message IDs and payloads |
| [Web interface](nuevo_ui/README.md) | Dashboard controls, live plots and CSV recording |
| [ROS 2 workspace](ros2_ws/README.md) | Bridge, sensor drivers, vision and robot nodes |
| [Robot profiles](robots/README.md) | Drive geometry, motor channels and sensor settings |
| [Python programs](programs/README.md) | Starter program, examples and diagnostics |
| [Simulation](simulation/README.md) | Laptop setup and MuJoCo navigation tests |
| [Project archive](archive/README.md) | Historical designs, programs and project notes |

## Showcase

Teams from UCLA’s Class of 2026 built these robots. Explore their projects in the [MAE 162 capstone gallery](https://pochihh.github.io/ucla-162-gallery/).

[![Seven student-built robots with different grippers, arms and drive systems.](docs/images/student-robots.webp)](https://pochihh.github.io/ucla-162-gallery/)

## Licensing

NUEVO welcomes educational and commercial use.

- **Software** — The [MIT License](LICENSE) covers NUEVO’s original code, firmware, examples and documentation.
- **Hardware** — [CERN-OHL-P-2.0](hardware/LICENSE) covers NUEVO’s original schematics, PCB layouts and mechanical designs. See the [hardware notices](hardware/README.md#licensing) when sharing designs or distributing boards.

Third-party materials retain their own licenses.

---

NUEVO stands for *Navigation Unit for Education and Versatile Operations*. [UCLA MAE 162 course manuals](https://github.com/pochihh/162D-E_Manuals_2027)
