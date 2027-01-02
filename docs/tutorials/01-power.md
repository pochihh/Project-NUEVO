# Tutorial 1. Inspect the board and set the power rails

[All tutorials](../../README.md#tutorials) · [Parts and assembly](../getting-started/build.md) · [Rev. C design](../../hardware/nuevo-board/rev-c/README.md) · [Rev. B schematic](../../hardware/nuevo-board/rev-b/schematic/SCH_Schematic1_2026-02-13.pdf)

**Goal** — Prove that the controller supplies the right voltages before adding either computer or any actuator.

**What you need** — An assembled NUEVO PCB with its specified fuse, the matching schematic, a suitable current-limited DC bench supply and mating lead, a multimeter with insulated probes or clips, an insulated trim tool and the ratings for your modules and servos. Work with someone experienced in bench power checks.

**Check the revision printed on the board.** The illustrations, terminal names and schematic sheet numbers here are for Rev. B. For Rev. C, use the schematic and layout in the EasyEDA Pro project to identify the matching terminals, jumpers and test points. If the markings or components differ, stop and check the matching electrical drawings.

## 1. Find each module with power disconnected

![Controller assembly with the supplies at upper left, stepper sockets at the top, servo board at upper right and DC drivers along the right.](../images/controller.png)

The picture shows the finished stack. For this first check, leave the Mega, Pi, plug-in drivers, PCA9685, sensors and actuators disconnected. Remove USB power too.

| Find it on the board | What it does |
| --- | --- |
| XT60 input, fuse and two converters | Distribute battery power, provide logic power and set the separate servo supply. |
| Pi and Mega headers | Connect the Pi’s ROS 2 and browser interface to the Mega’s motor and I/O firmware. |
| Four stepper sockets and eight limit inputs | Accept stepper drivers and report travel limits. The inputs share signals with buttons 3–10. |
| PCA9685 connector | Carries I²C and logic power. A jumper separately feeds the servo power bus. |
| Two dual H-bridges and four encoder connectors | Drive up to four DC motors and return wheel counts to the Mega. |
| Buttons, LEDs and expansion connectors | Provide local controls, indicators and connections for sensors. |

## 2. Prepare the first power check

1. Inspect both sides for solder bridges, debris, reversed components and bent pins. Support the board on a nonconductive surface. Verify the fuse and input polarity against sheet 1 of the schematic.
2. With all power disconnected, leave the two-pin `servo_v+` jumper open. Identify the supply disconnect. Set the supply voltage and current limit for the unloaded assembly before connecting it. If you lack the ratings or a suitable limit, resolve them before applying power.
3. Check the maximum voltage the supply or **fully charged** pack can deliver against every installed module. The motor drivers see battery voltage directly. A nominal 12 V pack can exceed a driver’s 12 V maximum.

## 3. Measure each rail

![Rev. B assembled example. The fuse and battery connector sit above the blue VR1 trimmer. The terminal banks provide ground, battery, 3.3 V, 5 V and the adjustable servo supply.](../images/power-rev-b.png)

Use the photo to locate the terminals. Read the silkscreen on your board before probing. The photo shows an assembled robot with wiring already attached.

1. With the supply off, set the meter to **DC volts** on a range above the supply voltage. Plug black into **COM** and red into **V**. Clip black to **GND** and red to **BAT**. [Meter setup](https://www.fluke.com/en-us/learn/blog/digital-multimeters/how-to-measure-dc-voltage-with-a-digital-multimeter)
2. Apply power briefly. Disconnect immediately for reversed polarity, unexpected current limiting, heating, smoke or an unstable reading. LEDs alone cannot confirm voltage.
3. Check the following terminals one at a time. Turn off and disconnect power before moving clips. Compare each reading with the design and the limits of the devices you will connect.

| Red lead | Expected reading relative to GND |
| --- | --- |
| BAT | Positive, close to the applied input voltage |
| 3V3 | About 3.3 V |
| 5V | About 5 V |
| Servo output, `SERVO_V_OUT` | Adjustable. Measure it before fitting the jumper. |

## 4. Set servo power

![With the module removed, the servo_v+ jumper is beside the header. On the installed PCA9685, the middle red row supplies V+ to servos.](../images/servo-power.png)

The blue **VR1** trimmer sets the motor supply for the servos. **V+** on the PCA9685 module carries that power. **VCC** powers its logic and stays on a separate supply. Never feed the adjustable rail into VCC. See the [module pinout](https://learn.adafruit.com/16-channel-pwm-servo-driver/hooking-it-up) and [PCA9685 data sheet](https://www.nxp.com/docs/en/data-sheet/PCA9685.pdf).

1. Choose a voltage within the operating range of **every** connected servo and the module’s V+ power path. If you have no servos or their ratings are unknown, leave the jumper open.
2. Keep the module and servos unplugged. With power off, turn VR1 a small amount. Reapply power and read `SERVO_V_OUT` against GND. Use the change in the reading to establish direction. Repeat until the supply is stable at your target.
3. Disconnect power and confirm the rails have discharged. If using the onboard supply, fit the `servo_v+` jumper and the correctly oriented PCA9685. Keep servos unplugged. Do not connect a second servo supply.
4. With the meter connected and servos still unplugged, reapply power. Recheck V+ and logic VCC separately against GND, powering down between probe changes. Sheet 3 shows the jumper feeding V+ and `5V_SYS` feeding logic. Disconnect power again before assembly.

**Ready to continue** — You can identify the modules, the measured logic rails are within the connected hardware’s limits, and the servo supply is either verified or disconnected. Leave the board unpowered.

[Next tutorial · Test the Arduino on its own](02-arduino.md)
