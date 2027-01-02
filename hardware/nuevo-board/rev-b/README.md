# The NUEVO Board - User Guide

> **Rev. B only.** See the [archived Rev. B pin table](../../../archive/hardware/nuevo-board/pin_table_rev_B.md) for this board and [Rev. C](../rev-c/README.md) for the current design.

**Navigation Unit for Education and Versatile Operations**

**Board Revision:** Rev. B
**Last Updated:** 2026-02-13

---

## Overview

The NUEVO Board is the main controller board for the NUEVO robotics platform. It integrates power management, motor control interfaces, and communication between the Arduino Mega 2560 microcontroller and Raspberry Pi 5.

**Design Philosophy:** This board uses a modular architecture with off-the-shelf motor driver and PWM modules. The custom PCB focuses on robust power management, clean signal interfaces, and educational accessibility.

**Key Features:**
- Dual DC-DC buck converters (5V for logic, adjustable 5-10V for servos)
- Support for 4 DC motors with quadrature encoders (full 4x resolution)
- Support for 4 stepper motors (A4988/DRV8825 driver sockets)
- Support for up to 16 servos (via external PCA9685 module)
- Arduino ↔ Raspberry Pi UART communication with level shifting
- 6 Qwiic connectors for I2C sensor expansion (4 Arduino, 2 RPi)
- 10 user buttons / limit switches
- RGB LED strip support (WS2812B)

---

## Quick Specifications

### Power System
- **Input** — XT60 battery connector. Check the fully charged pack voltage against the installed drivers before connecting it.
- **5V Rail:** Up to 6A (Raspberry Pi 5, Arduino, sensors, encoders)
- **Servo rail** — Set VR1 for the installed servos and confirm the output with a meter.
- **Protection:** 15A replaceable fuse, reverse polarity protection, power switch

### Motor Control (External Modules)
- **DC Motors:** 4 motors via 2 dual-channel H-bridge modules (external)
  - Encoder support: 4x quadrature resolution on all motors
  - Current sensing on all channels
- **Stepper Motors:** 4 sockets for A4988/DRV8825 driver modules (on-board)
- **Servo Motors:** Up to 16 servos via PCA9685 I2C PWM module (external)

### Communication
- **Arduino ↔ Raspberry Pi:** UART Serial2 (pins 16/17) with 5V ↔ 3.3V level shifting
- **I2C Expansion:** 6 Qwiic connectors (JST-SH 4-pin)
  - 4 on Arduino bus (voltage-selectable: 5V or 3.3V per bank)
  - 2 on Raspberry Pi bus (3.3V only)

### User Interface
- **LEDs:** 5 status/user LEDs (red, green, blue, orange, purple)
- **RGB LED:** 1 on-board WS2812B + extension socket for external strips
- **Buttons:** 2 dedicated on-board buttons + 8 dual-purpose button/limit switch inputs
- **Power Indicators:** 5V rail LED, servo rail LED, power-good LED

---

## Getting Started

Start with [Tutorial 1, board and power checks](../../../docs/tutorials/01-power.md). Leave both computers and plug-in loads disconnected until you verify the rails. The battery feeds the H-bridges directly. Check the fully charged voltage against the rating of each installed module.

Continue with the [Mega bench tests](../../../docs/tutorials/02-arduino.md) before adding the Pi. Use the [schematic](schematic/SCH_Schematic1_2026-02-13.pdf) to identify the nets on your assembly.

## Board Layout & Connectors

### Power Connectors

| Connector | Type | Location | Function |
|-----------|------|----------|----------|
| **J_BAT** | XT60 female | Left edge | Battery input (7.4V-24V) |
| **SW1** | Toggle/rocker switch | Left edge | Main power ON/OFF |
| **F1** | Blade fuse holder | Near battery input | 15A replaceable fuse |
| **VR1** | Trimmer potentiometer | Beside the servo converter | Sets `SERVO_V_OUT` |

### Motor Connectors

**DC Motors (H-Bridge Module Interface):**
- Each dual H-bridge serves two channels, M1/M2 or M3/M4. The separate motor power input and motor outputs are on the driver module.
- **M1_ENC** through **M4_ENC** carry B, GND, A and +5 V on pins 1–4. See the [encoder photo and hand test](../../../docs/tutorials/02-arduino.md#5-test-a-dc-motor-and-encoder).

**Stepper Motors (On-Board Driver Sockets):**
- **STP1** through **STP4** are the four motor connectors. For the A4988, pins 1–4 connect to 2B, 2A, 1A and 1B. Check the [plug orientation](../../../docs/tutorials/02-arduino.md#wire-the-two-coils).
- Each socket has three mode jumpers and one EN jumper under the driver.

**Servo Motors (PCA9685 Interface):**
- **P1** connects the module to the Mega I²C bus, ground, logic supply and separate servo power.
- Servos plug into PCA9685 module, not directly into main PCB

### Communication Connectors

**Qwiic I2C (Arduino Bus - 3.3V, Level-Shifted):**
- **J_QWIIC_1** to **J_QWIIC_4**: 4 Qwiic connectors (JST-SH 4-pin, 1mm pitch)
- All connectors on Arduino I2C bus (pins 20/21 SDA/SCL)
- **Voltage:** 3.3V (compatible with all Qwiic/STEMMA QT devices)
- **Level shifting:** TXS0102 translates Arduino 5V ↔ Qwiic 3.3V automatically
- **Pin definition** (for custom cables):
  - Pin 1: GND (black wire)
  - Pin 2: 3.3V (red wire)
  - Pin 3: SDA (blue wire)
  - Pin 4: SCL (yellow wire)

**Qwiic I2C (Raspberry Pi Bus - 3.3V Native):**
- **J_QWIIC_RPI1**, **J_QWIIC_RPI2**: 2 connectors on RPi I2C bus (GPIO2/GPIO3)
- **Voltage:** 3.3V (no level shifting needed)
- Same pin definition as Arduino Qwiic connectors

**Arduino ↔ Raspberry Pi UART:**
- Internal connection via level shifter (not externally exposed)
- Arduino Serial2 (pins 16/17) ↔ RPi GPIO14/GPIO15

### User Interface Connectors

**Buttons (On-Board):**
- **BTN1**, **BTN2**: Dedicated user buttons (pins 38, 39)

**Dual-Purpose Button/Limit Switch Inputs:**
- **BTN3/LIM1** to **BTN10/LIM8**: 8 dual-purpose inputs (pins 40, 41, 48-53)
- Each button shares a signal with a three-pin JST XH connector (+5 V, GND, signal).

**LEDs:**
- **LED1** (Green): System OK indicator (pin 44, PWM)
- **LED2** (Red): Error/low battery indicator (pin 5, digital only - no PWM)
- **LED3** (Blue): User LED (pin 45, PWM, exposed)
- **LED4** (Orange): User LED (pin 46, PWM, exposed)
- **LED5** (Purple): User LED (pin 47, digital only, exposed)

**RGB LED:**
- **D_RGB1**: On-board WS2812B LED (pin 42)
- **J_NEOPIXEL**: 3-pin extension socket (DIN, 5V, GND) for external LED strips

---

## Configuration & Jumpers

### 1. Servo Power Jumper (PCA9685)

The `servo_v+` jumper connects `SERVO_V_OUT` to the module’s **V+** bus when fitted. **VCC** connects to `5V_SYS` separately. Leave the jumper open during adjustment and whenever a separate source supplies V+. Disconnect all power before changing the jumper.

### 2. Limit switch inputs

Pin 1 supplies a fixed 5 V. Connect a normally open mechanical switch across pin 2 (GND) and pin 3 (signal). See the [switch test](../../../docs/tutorials/02-arduino.md#2-check-buttons-limits-and-voltages).

### 3. Stepper Microstepping Configuration

With power off, fit the **EN** cap across the bottom pair to pull RESET and SLEEP high. The Mega controls the separate ENABLE pin. Use the other three pairs for the step size. See the [annotated A4988 socket](../../../docs/tutorials/02-arduino.md#set-the-jumpers-before-inserting-the-driver).

| M0 / MS1 | M1 / MS2 | M2 / MS3 | A4988 Mode | DRV8825 Mode |
|--------|--------|--------|------------|--------------|
| Open   | Open   | Open   | Full step  | Full step    |
| Closed | Open   | Open   | 1/2 step   | 1/2 step     |
| Open   | Closed | Open   | 1/4 step   | 1/4 step     |
| Closed | Closed | Open   | 1/8 step   | 1/8 step     |
| Closed | Closed | Closed | 1/16 step  | 1/32 step    |

**Recommended Settings:**
- **1/16 microstepping (A4988):** Smooth motion, good for most applications
- **1/8 microstepping:** Balance between smoothness and speed
- **Full step:** Maximum speed, used for rapid positioning

**Configuration:**
- Jumper CLOSED = Insert jumper cap (shorted)
- Jumper OPEN = Remove jumper cap

### 4. Servo Rail Voltage Adjustment

[Measure and adjust VR1](../../../docs/tutorials/01-power.md#4-set-servo-power) before connecting servos. Check the limits of the module and every attached servo. Never use VCC as a servo voltage test point.

## Usage Guidelines

### Power Budget and Current Limits

**15A Fuse (Default):**
- Adequate for typical operation (2-3 motors running, servos idle)
- **Peak currents** (all motors stalled) can exceed 15A and blow fuse
- Disconnect power and investigate the cause of a blown fuse. Retain the specified fuse rating.

**Staggered Motor Startup:**
- Avoid starting all motors simultaneously (reduces inrush current)
- Firmware should implement sequential startup where possible

### H-Bridge Voltage Compatibility

**Default H-Bridge Module (DC5-12V 30A Dual Channel):**
- **Maximum:** 12V (do NOT use with batteries >12V)
- **Minimum:** 5V (battery voltage directly powers motors)

**If using >12V batteries:**
- Replace with BTS7960 H-bridge modules (5-27V rating)
- Or use voltage regulator to step down battery voltage to motor supply

### Arduino Pin Usage Notes

**Serial Ports:**
- **Serial0 (USB):** Programming and debug only
- **Serial2 (pins 16/17):** Reserved for Raspberry Pi communication (do NOT use for other purposes)
- **Serial1 (pins 18/19):** NOT AVAILABLE (used for M2 encoder interrupts)
- **Serial3 (pins 14/15):** NOT AVAILABLE (used for stepper STEP signals)

**PWM Limitations:**
- **Pin 5 (LED_RED):** Digital ON/OFF only (no PWM or breathing - Timer 3 conflict with steppers)
- **Pin 47 (LED_PURPLE):** Digital ON/OFF only (not PWM-capable)

**Interrupt Pins (Rev. B):**
- **INT0 (pin 2):** M1_ENC_A (highest priority)
- **INT1 (pin 3):** M1_ENC_B
- **INT4 (pin 19):** M2_ENC_B
- **INT5 (pin 18):** M2_ENC_A
- **PCINT (pins 11, 12):** M4_ENC_A, M4_ENC_B
- **PCINT (A14, A15):** M3_ENC_A, M3_ENC_B

### Encoder Configuration (Firmware)

**4x Quadrature Mode (All Motors):**
- Motors 1 and 2 (wheels): Full hardware interrupts (INT0-INT5)
- Motors 3 and 4 (manipulators): Pin Change Interrupts (PCINT)
- The [reference encoder](../../../firmware/docs/motion_control.md#encoder-interrupts) gives 1,440 counts per revolution at 4×.

**Encoder Power:**
- All encoders powered from 5V rail (~20mA each)
- Encoder VCC pins have 100nF decoupling capacitors

---

## Troubleshooting

### Power Issues

**No LEDs illuminate when power switch is ON:**
- Disconnect power before inspecting the fuse or removing modules
- Check battery voltage and polarity against the limits for this assembly
- Check power switch is in correct position
- Measure voltage after fuse (should match battery voltage)

**5V power indicator OFF, but battery voltage present:**
- 5V buck converter may have shut down due to overcurrent or thermal protection
- Disconnect all loads (unplug Raspberry Pi, modules)
- Power cycle and check if 5V LED illuminates
- If still off, buck converter may be damaged

**Servo rail indicator OFF:**
- Check servo rail buck converter enable pin (should be pulled high)
- Measure input voltage to buck converter (should match battery)
- Isolate the loads and repeat the [servo supply check](../../../docs/tutorials/01-power.md#4-set-servo-power).

**Power-good LED behavior:**
- **ON:** 5V power from buck converter (normal)
- **OFF:** 5V backfed from Raspberry Pi USB-C (ideal diode blocking buck)
- **Flickering:** Potential voltage conflict or unstable 5V rail

### Motor Control Issues

**DC motors not responding:**
- Check H-bridge module power connections (V+, GND from battery rail)
- Verify Arduino PWM and direction pins are connected to correct H-bridge inputs
- Measure voltage at H-bridge EN pin (should be PWM signal, 0-5V)
- Test motor directly with bench power supply to rule out motor failure

**Encoders not counting:**
- Check encoder power (5V, GND) at encoder connector
- Verify encoder signal wires (A, B) are connected to correct Arduino pins
- Use oscilloscope to verify encoder generates pulses when motor shaft rotates
- Check firmware ISR handlers are enabled for correct pins

**Steppers not moving:**
- Verify stepper driver module is properly seated in socket
- With power disconnected, check the EN cap and the two coil pairs at the motor plug.
- Measure voltage at driver STEP pin (should see pulses when moving)
- Check driver ENABLE pin is LOW (active low enable)
- Verify motor power (VMOT) is present on driver module

### Communication Issues

**Arduino-Raspberry Pi UART not working:**
- Check level shifter power (5V on Arduino side, 3.3V on RPi side)
- Verify UART pins: Arduino TX2 (16) → RPi RXD (GPIO15), Arduino RX2 (17) ← RPi TXD (GPIO14)
- Test with loopback: Short TX to RX on one side and send test data
- Check the baud rate on both sides. The current Pi link uses 200000 baud. USB debug output uses 115200 baud.

**I2C devices not detected:**
- Verify correct Qwiic voltage jumper setting (5V or 3.3V) for your device
- Check I2C pull-up resistors are present (should measure ~2.5V on idle bus)
- Use I2C scanner sketch to detect device addresses
- Verify SDA/SCL are not swapped

**Qwiic connectors not working:**
- Check which bank (A or B) and which bus (Arduino or RPi)
- Arduino banks A and B are on same I2C bus (pins 20/21) - voltage jumpers only affect level shifting
- RPi Qwiic connectors are separate bus (GPIO2/3) - always 3.3V

### LED/Button Issues

**Status LEDs not working:**
- Check Arduino pin assignments in firmware match PCB (see pin table)
- For LED_RED (pin 5): Digital ON/OFF only, PWM disabled due to Timer 3 conflict
- Measure voltage at LED pin (should be 0V when OFF, 5V when ON)

**User buttons not responding:**
- Verify INPUT_PULLUP mode is enabled in firmware
- Check button pins read HIGH when not pressed, LOW when pressed
- Test with multimeter: Measure pin voltage (should be ~5V idle, ~0V pressed)

**Limit switches triggering incorrectly:**
- Check that pin 2 is ground and pin 3 is signal. Pin 1 supplies 5 V.
- Verify limit switch type (normally-open vs normally-closed)
- Adjust firmware pin mode (INPUT_PULLUP for most sensors)

### Thermal Issues

**Buck converters overheating:**
- Normal: Converters may reach 60-80°C under load (warm to touch)
- Excessive: >100°C indicates problem (too hot to touch)
- Reduce load current or add heatsinks to converter ICs
- Verify thermal vias are connected to bottom ground plane

---

## Safety Warnings

⚠️ **IMPORTANT SAFETY INFORMATION:**

1. **Never hot-plug motors or high-current connections** while board is powered
2. **Always verify voltage settings** before connecting new modules
3. Keep the load within the ratings of the board, fuse, wiring and supply.
4. **Ensure proper ventilation** for DC-DC converters under heavy load
5. **Use appropriate wire gauge** for motor power (≥18 AWG for high-current motors)
6. **Keep exposed conductors away from metal chassis** to prevent shorts

---

## About the Name

**NUEVO** = **N**avigation **U**nit for **E**ducation and **V**ersatile **O**perations

The NUEVO Board is designed as a flexible, modular platform for teaching robotics concepts while supporting diverse project configurations - from wheeled robots to manipulator arms.

---

## Additional Resources

- **Technical Specifications:** See `SPECIFICATIONS.md` for complete electrical and mechanical details
- **Pin Assignments:** Detailed pin tables in `SPECIFICATIONS.md` (Rev. A and Rev. B)
- **Firmware Guide:** See [Firmware](../../../firmware/README.md) for Arduino code examples and configuration
- **ROS2 Integration:** See [ROS 2 workspace](../../../ros2_ws/README.md) for Raspberry Pi setup and UART protocol
- **Schematic & Layout:** See `schematic/` and `layout/` folders for PDF exports

---

## Revision History

| Version | Date | Changes |
|---------|------|---------|
| **Rev. B** | 2026-02 | Full 4x encoder support on all motors, relocated pins for interrupt optimization, Timer 3 conflict resolved |
| **Rev. A** | 2025-12 | Initial production design |

---

[Back to the hardware guide](../../README.md)
