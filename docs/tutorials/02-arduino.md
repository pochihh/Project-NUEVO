# Tutorial 2. Test the Arduino on its own

[All tutorials](../../README.md#tutorials) · [Previous tutorial](01-power.md) · [Firmware tests](../../firmware/tests/README.md)

**Goal** — Use the Arduino Mega 2560 and Serial Monitor to check the board, then wire and test one actuator at a time. **Leave the Raspberry Pi physically disconnected throughout.**

Start with [the Mega](#1-prepare-the-mega) and [board checks](#2-check-buttons-limits-and-voltages). Follow the sections for the hardware you have, then [restore the robot firmware](#6-restore-the-robot-firmware).

| Device | First test | What to look for |
| --- | --- | --- |
| [A4988 stepper](#3-test-a-stepper-with-an-a4988) | Move 20 steps each way | The shaft returns to its mark |
| [PCA9685 servo](#4-test-a-servo-with-the-pca9685) | Center one servo and make a small movement | The shaft follows the command without binding |
| [DC motor and encoder](#5-test-a-dc-motor-and-encoder) | Count by hand, check direction, then regulate speed | The correct channel counts in the commanded direction and stops |

## 1. Prepare the Mega

1. Complete [Tutorial 1](01-power.md). Disconnect the bench supply, battery and USB. Wait for the rails to discharge. Leave motors, plug-in drivers and servos disconnected.
2. Match the Mega headers to the controller footprint. Check both ends of each row for offset pins before pressing the boards together. Keep the USB port accessible.
3. Open the full project on your computer. If you need a copy, [fork NUEVO and clone your fork](../guides/git.md). You'll use the same fork on the Pi in Tutorial 3. In Arduino IDE, open **Boards Manager** and install **Arduino AVR Boards** if needed. The repository includes the device libraries. Keep the default compiler settings.
4. Connect the Mega with a USB data cable. Select **Tools → Board → Arduino AVR Boards → Arduino Mega or Mega 2560**, processor **ATmega2560**, then select the port that appeared under **Tools → Port**.
5. Open [test_user_io.ino](../../firmware/tests/test_user_io/test_user_io.ino). Click **Verify**, then **Upload**. Open **Tools → Serial Monitor**, select **115200 baud** and **Newline**. Send one command per line. Capitalization matters.
6. For each new sketch, isolate actuator power, open its `.ino` file, then verify, upload and reopen Serial Monitor. Each upload replaces the previous program. Opening Serial Monitor can reset the Mega and restart the sketch.

**If the IDE cannot find `src/config.h`**, check that the sketch’s `src` link resolves to [firmware/arduino/src](../../firmware/arduino/src/). If your checkout lost the link, make a separate copy of the test folder and replace the broken link in that copy with the complete `src` directory.

### Before applying board or motor power

- Use the fused, current-limited setup from Tutorial 1. Confirm that your assembly supports USB communication while the board supply is on. If the two sources can backfeed each other, resolve the power arrangement before proceeding.
- Secure the motor body and chassis. Lift the wheels clear, remove linkages and keep hands and cables clear of shafts. Have an experienced person supervise the first powered run.
- Keep a physical power disconnect within reach. These sketches run independently of the production safety checks. **Cut actuator power immediately** for unexpected motion, binding, a current surge, rapid heating or a reset.
- **Before changing a plug, jumper or driver**, disconnect all supplies including USB and wait for discharge. Never unplug a powered stepper. Leave only the device under test connected.

The figures show the Rev. B reference assembly. Match the printed revision and connector markings to the [Rev. C design](../../hardware/nuevo-board/rev-c/README.md) or [Rev. B schematic](../../hardware/nuevo-board/rev-b/schematic/SCH_Schematic1_2026-02-13.pdf) and [layout](../../hardware/nuevo-board/rev-b/layout/PCB_PCB1_1_2026-02-13.pdf). In Rev. C, use the **Motors+UI** and **StepperDrive** sheets. Stop if the markings differ.

## 2. Check buttons, limits and voltages

![The five LEDs and button 3 on the board, with limit inputs 1–4 in the left column and 5–8 in the right column.](../images/buttons-limits.webp)

1. With `test_user_io` running, watch the five LEDs and RGB LED light in sequence. Send `g1` and then `g0`. The green LED should turn on and off.
2. Press and release buttons 1–5 individually. Each press toggles one LED, in order from red through green, blue, orange and purple. Buttons 6–9 cycle the RGB color. Button 10 clears the five individual LEDs. Send `n0` to turn off the RGB LED.
3. Press button 3. Look for `[BTN3/LIM1] PRESSED`, then `[BTN3/LIM1] released`. The sketch prints a status report every two seconds. Send `?` for help.
4. If you have a normally open mechanical switch, power down. In the photo, the three contacts in `LIM_1` run left to right from pin 1 to pin 3. Confirm the orientation on your drawing. Connect **COM** to pin 2 (GND) and **NO** to pin 3 (signal). Leave pin 1 (+5 V) unused. Do not short +5 V to ground. If you have no switch, skip to step 6.
5. Reconnect USB and press the switch with button 3 released. Expect the same messages as button 3. The two share an input. Likewise, LIM 2–8 share buttons 4–10. If the input stays active, disconnect power and check for a stuck button or a wire on the normally closed contact.
6. Upload [test_voltage.ino](../../firmware/tests/test_voltage/test_voltage.ino). With the board supply on and actuators disconnected, compare the battery, 5 V and servo readings printed each second with your meter readings from Tutorial 1. Resolve any unexplained difference before continuing.

## 3. Test a stepper with an A4988

Use a four-wire bipolar motor, a compatible A4988 carrier, a jumper cap, a multimeter and an insulated trim tool. This walkthrough uses the first socket, **STP1**. The sketch numbers the four sockets **0–3**. The Robot API numbers them **1–4**.

### Set the jumpers before inserting the driver

![STP1 viewed from above. M0, M1 and M2 are open, EN is capped. The A4988 pinout shows VMOT at upper right and the current trimmer at the bottom.](../images/a4988-setup.webp)

1. Upload [test_stepper.ino](../../firmware/tests/test_stepper/test_stepper.ino) with motor power isolated. Check for `Stepper 0: DISABLED`, then disconnect all power.
2. Face the board as shown, with the white motor connector at the top. Find the four **horizontal pairs** of pins inside the socket. A closed pair has a cap across its two pins. An open pair has no cap. Never bridge adjacent rows.
3. **Fit one cap across the bottom pair, EN.** This connects the A4988’s RESET and SLEEP pins to logic power. Leave M0, M1 and M2 open for full steps. The driver covers these jumpers once installed.
4. Find **VMOT** on the module and **VM** on the PCB. Match those corners, then check that **EN** is across from VMOT and **DIR** is at the other end of the EN row. Verify both rows of eight pins before seating the module. A reversed carrier can damage the board. Trimmer position varies between manufacturers.
5. Leave the motor unplugged. Check that the capacitor beside the socket is fitted with the correct polarity and the input supply suits the driver and the rest of the board. VMOT receives the battery rail.

The **EN jumper** wakes the driver. A separate **active-low ENABLE pin** switches the coil outputs. The [stepper driver](../../firmware/arduino/src/drivers/StepperMotor.cpp) configures STEP, DIR and ENABLE as Arduino outputs. On STP1 these are D14, D22 and D26. Each rising STEP edge advances one increment, DIR selects direction, and `e0` drives ENABLE low. The blue LED indicates this enable signal. It cannot confirm the jumper, coil current or shaft movement.

### Set the coil current limit

1. Find the motor’s **rated current per phase**, your carrier’s safe current for the installed cooling and its current-sense resistance `Rs`. Use the lower current limit or less. If the ratings or sense resistor value are unknown, stop here.
2. For the [A4988](../../hardware/datasheets/A4988.pdf), calculate **VREF = 8 × Rs × current limit** using ohms and amperes. For example, the pictured carrier has two `R100` resistors. Use the value of **one** resistor (0.100 Ω). For a 0.10 A limit, the target is **8 × 0.100 × 0.10 = 0.080 V**. A carrier with 0.068 Ω resistors needs a different setting. Supply current does not tell you the current in a coil.
3. With power off and the motor unplugged, set the meter to DC volts. Connect black to GND and red to the carrier’s documented VREF point. Use the trimmer wiper only if the manufacturer identifies it as VREF. Secure the probes so they cannot bridge nearby pins.
4. Power the board with the driver disabled. Read VREF and switch off. After discharge, turn the trimmer a small amount with an insulated tool. Power up and measure again to establish which direction increases VREF. Repeat until you reach your target. Disconnect all power before removing probes.
5. Check your [carrier’s current-setting and cooling instructions](https://www.pololu.com/product/1182). Other driver types, including the DRV8825, use different settings.

### Wire the two coils

![Looking down at STP1 and at the plug with the metal windows visible and wires down. Left to right the outputs are 1B, 1A, 2A and 2B.](../images/stepper-wiring.webp)

1. Disconnect the motor cable at the board. Set the meter to resistance. Pick one lead and find the one other lead that gives a finite winding resistance. Mark these two as coil 1.
2. Check that the remaining pair has a similar resistance and that the two pairs are electrically isolated. A five-wire motor with a shared common needs a different arrangement. See [bipolar motor wiring](https://www.pololu.com/docs/0J88) before proceeding with any other lead count.
3. Use a mating four-pin JST XH plug. With the metal contact windows facing you and the wires down, check each contact against the table. The mating face gives a mirrored view. Follow the measured pairs, since wire colors vary.

| Left to right in the figure | STP1 pin | A4988 output | Winding |
| --- | --- | --- | --- |
| First | 4 | 1B | Coil 1 |
| Second | 3 | 1A | Coil 1 |
| Third | 2 | 2A | Coil 2 |
| Fourth | 1 | 2B | Coil 2 |

4. With all power still off, seat the keyed plug in STP1. Mark the shaft with a pen so a small rotation is visible. Keep it free of loads and hard stops.

### Run a short move

Restore power and open Serial Monitor. Wait for the status line after each motion. **Capital `S` stops pulses on all axes. It can leave the coils energized.** Use `d0` to release axis 0.

| Send in order | What to check |
| --- | --- |
| `L` | ST1 reports `open` with the switch released. Hold button 3 or LIM 1 and send `L` again. Expect `TRIGGERED`. Release it. The other axes report `not configured` with the default settings. |
| `e0` | The blue indicator lights and the motor can develop holding torque. |
| `v0,200` | The speed limit changes to 200 STEP pulses per second. |
| `m0,20` | The shaft moves once. The next two-second status report should show `[IDLE]` and `Pos: 20` from a fresh start. |
| `m0,-20` | The shaft returns to the mark and the reported position returns to zero. |
| `d0` | The indicator goes out and the status changes to `DISABLED`. Cut power. |

`Pos` counts commanded steps. The Mega has no stepper encoder to confirm motion. If the count changes but the shaft stays still, power down and check VMOT, the EN cap and coil pairing. If it vibrates, recheck the pairs and VREF before trying again. **Ordinary moves ignore the homing switch.** Leave homing for a setup with verified switch wiring and direction.

### Try microstepping

Power down before removing the carrier or changing caps. Keep EN closed. The three mode rows map to the [A4988 mode inputs](https://www.pololu.com/product/1182) in this order.

| Mode | M0 / MS1 | M1 / MS2 | M2 / MS3 | Pulses per turn for a 1.8° motor |
| --- | --- | --- | --- | ---: |
| Full | Open | Open | Open | 200 |
| Half | Closed | Open | Open | 400 |
| Quarter | Open | Closed | Open | 800 |
| Eighth | Closed | Closed | Open | 1,600 |
| Sixteenth | Closed | Closed | Closed | 3,200 |

For a 1.8° direct-drive motor, 20 full steps turn the shaft 36°. Close M0 alone, reinstall the carrier with VMOT aligned and repeat the test. The same 20 pulses now turn it 18°. A gearbox reduces the output angle further.

## 4. Test a servo with the PCA9685

Use one unloaded positional servo rated for **50 Hz** and a **1,500 µs** center pulse. Remove the horn or disconnect the linkage. A continuous-rotation servo interprets the pulse as a speed command, so this position test does not apply.

![PCA9685 viewed with the green power terminal at the top. Channel 0 is the far-left column and channel 15 is the far-right column. Each column has PWM above V+ above GND.](../images/servo-channels.webp)

### Check communication and power separately

1. Disconnect all power and the stepper motor. Leave servos unplugged. Check the PCA9685 header alignment against the [module and jumper photo](01-power.md#4-set-servo-power). The Mega uses D20 for SDA and D21 for SCL.
2. Upload [test_i2c_scanner.ino](../../firmware/tests/test_i2c_scanner/test_i2c_scanner.ino). Look for `Device found at 0x40` at 100 kHz. You may also see the broadcast address `0x70`. If `0x40` is missing, power down and check the header, logic VCC, ground and address pads. The stock sketch expects `0x40`.
3. With the servo still unplugged, follow [Tutorial 1](01-power.md#4-set-servo-power) to check **V+ against GND** at the servo header. VCC powers the chip. V+ powers the servo. Confirm V+ is within the servo’s rating. For onboard power, fit `servo_v+` only with power off. Leave the green terminal free of any second supply.
4. Isolate servo power. Upload [test_servo.ino](../../firmware/tests/test_servo/test_servo.ino). Send capital `V`. Check for `Last I2C error: 0` and no channel read errors. The sketch reads back channels 0–3.
5. Disconnect power. Locate **channel 0**, the leftmost column in the photo. Match the servo plug’s signal wire to **PWM** (yellow row), power to **V+** (red) and ground to **GND** (black). All three wires go in **one column**. Check the [header markings](https://learn.adafruit.com/16-channel-pwm-servo-driver/hooking-it-up) and your servo’s pinout before powering up.

### Center the shaft and check a small change

Power up with the shaft clear. The sketch uses **0–15**, so channel 0 is **servo 1** in the Robot API. Send each command separately.

| Send | What to check |
| --- | --- |
| `e` | The sketch reports that outputs are enabled. |
| `c0` | Channel 0 receives a 1,500 µs pulse. The shaft may already be centered. |
| `V` | Look for `Ch0: 1500µs`, about 307 ticks and `[MATCH]`. This checks the PCA9685 register. Watch the shaft to verify movement. |
| `s0,1550` | If the servo supports 1,550 µs, the shaft should move a small distance. Stop if it binds or buzzes continuously. |
| `c0` | The shaft returns to center. |
| `d` | The sketch stops any sweep and reports disabled. **Switch off servo power before touching the horn or connector.** |

On NUEVO, the PCA9685 output-enable pin is grounded. [The sketch’s disable function](../../firmware/arduino/src/drivers/ServoController.cpp) can leave the previous pulse active. Never rely on `d` to remove torque.

If the register matches but the shaft does not move, check V+ at the header, plug orientation and the channel number. The sketch maps 0–180° to 500–2,500 µs. Many servos have a narrower [pulse range](https://www.pololu.com/blog/17/servo-control-interface-in-detail). Avoid the `w0` and `W` sweep commands until you know the safe endpoints.

## 5. Test a DC motor and encoder

A DC motor has two connections. The **H-bridge** supplies motor current through two motor leads. The **encoder** sends two signals, A and B, back to the Mega so it can measure direction and speed. Start with **one motor on M1**, with the chassis secured and the wheel off the bench.

![The lower dual H-bridge has M2 above M1. The matching M1 encoder footprint shows, from the pin 1 dot upward, B, ground, A and 5 V.](../images/dc-motor-encoder.webp)

### Match the motor and feedback cables

1. Disconnect all power and unplug the servo. Check the [driver module](../../hardware/motor-drivers/README.md) against the motor voltage and stall current. Identify its supply input, ground and motor output terminals from the module markings. The control header carries signals and ground. The driver needs a separate motor power connection.
2. With the board oriented as in the [assembly view](01-power.md#1-find-each-module-with-power-disconnected), the lower dual driver serves M1 (A) and M2 (B). The upper driver serves M3 (A) and M4 (B). Label the motor leads and encoder plug with the same channel number.
3. Leave the two motor leads disconnected and insulated. Connect the encoder to **M1**. Check each wire by pin number before applying power. The dot marks pin 1 on the pictured footprint. Wire colors and connector order vary by manufacturer.

| Encoder pin | Signal | M1 connection |
| --- | --- | --- |
| 1 | Encoder B | Mega D3 |
| 2 | GND | Encoder ground |
| 3 | Encoder A | Mega D2 |
| 4 | +5 V | Encoder supply. Check compatibility first. |

### Turn the wheel by hand

1. Keep the H-bridge motor supply off. Upload [test_encoder.ino](../../firmware/tests/test_encoder/test_encoder.ino). The monitor prints four counts with the latest edge times in brackets every 200 ms.
2. Mark the wheel and note the starting M1 count. Turn it slowly by hand if the gearbox permits. Only M1 should change. Turn back and confirm the count changes in the opposite direction. Never force a gearbox that resists turning.
3. Turn the output shaft one full revolution and subtract the starting count. The reference encoder gives about **1,440 counts per turn** in 4× mode. Check your encoder and gearbox against the [firmware settings](../../firmware/docs/motion_control.md#encoder-interrupts) if the magnitude differs.
4. If a different channel counts, correct the plug pairing. If the count stays fixed or alternates by one, check encoder power and both A and B signals. Resolve this before powering the motor.

### Check direction before closing the control loop

The controller expects positive drive to produce increasing counts. Reversed feedback can make the controller accelerate when it should slow down. The following open-loop test applies a fixed drive level without trying to correct the speed.

**The [PWM test](../../firmware/tests/test_dc_motor_pwm/test_dc_motor_pwm.ino) runs automatically on M1 and M2. It repeats after reset and has no serial stop command.** Use it only with a free, unloaded wheel, one motor connected and a physical cutoff ready. If a fixed duty of 64/255 is unsuitable for your motor, skip this sketch and verify polarity with a supervised low-power test before using PID.

1. With motor power isolated, upload `test_dc_motor_pwm.ino`. Disconnect USB and all other supplies. Connect just the M1 motor leads to the matching H-bridge output pair. Keep the M1 encoder attached. Wire the fused supply to the module’s marked power input and common ground with the disconnect open. Check polarity before closing it.
2. Reconnect USB and open Serial Monitor. With motor power still isolated, watch the repeating two-second states. Wait for a `BRAKE` interval before applying motor power. Expect motion in either direction at the next transition.
3. Compare successive M1 counts **during** each moving interval. They should increase during `FORWARD @ PWM 64` and decrease during `REVERSE @ PWM -64`. The `BRAKE` intervals command zero drive and the wheel may coast.
4. Cut motor power after checking both directions. If the sign is wrong, disconnect all power, verify the channel pairing and reverse just the two motor leads if needed. Leave the encoder supply and ground alone. Repeat the check. If the motor stalls or feedback disappears, cut power immediately.
5. This sketch exercises M1 and M2 only. For M3 or M4, verify the drive and encoder signs independently with a supervised test on that channel. **Do not run closed-loop control on a channel with an unknown sign.**

### Run the speed and position test

1. With actuator power off, upload [test_dc_motor_pid.ino](../../firmware/tests/test_dc_motor_pid/test_dc_motor_pid.ino). This sketch uses encoder feedback to regulate speed and position. Reopen Serial Monitor and wait for `Lift all wheels. Send g to run all four motors, s to stop.`
2. Leave only the verified motor and its encoder connected. **`g` commands all four channels.** Send lowercase `s` first. Check for `Phase 5`, then apply motor power. The wheel should remain still.
3. Send `g`. Look for `Phase 0` and increasing M1 counts. Send `s` promptly, before the first five-second interval ends. Check for `Phase 5` and wait for motion to stop. Cut power immediately if speed runs away, feedback is absent or the wheel fails to stop.
4. Each line begins with `missed=`, followed by four groups in M1–M4 order. Each group gives **position in counts, velocity in counts/s and PWM output**. In phase 0 the speed target is +500 counts/s, about 21 RPM at 1,440 counts per turn. Watch the connected channel.
5. Once the short run and stop both work, send `g` again only if the wheel can turn freely through the entire sequence. Use `s` to abort at any time.

| Phase | Duration | Command |
| --- | --- | --- |
| 0 | 5 s | +500 counts/s |
| 1 | 5 s | −500 counts/s |
| 2 | 5 s | Zero speed |
| 3 | 5 s | Reset position to zero, then move to +720 counts |
| 4 | 5 s | Move to −720 counts relative to the same zero |
| 5 | Until the next `g` | Disable all four motors |

The last position change spans **1,440 counts**, one full turn on the reference motor. Disconnect power before testing another channel.

## 6. Restore the robot firmware

1. Disconnect actuator power and USB. Leave the Pi disconnected. Unplug the test motor and secure its leads.
2. Review the [battery, encoder and sensor settings](../../firmware/arduino/src/config.h). Reconnect the Mega by USB and open [arduino.ino](../../firmware/arduino/arduino.ino). Follow the [production upload steps](../../firmware/README.md#verify-and-upload).
3. Open Serial Monitor at **115200 baud**. Confirm the startup summary and `IDLE`. If you still see a bench-test menu or a fault, resolve it before reconnecting anything.
4. Disconnect USB and switch off the board. Keep it separate while preparing the Pi.

**Ready to continue** — Each fitted device passed its wiring, motion and stop checks. The production sketch is back on the Mega.

[Next tutorial · Set up the Raspberry Pi](03-raspberry-pi.md)
