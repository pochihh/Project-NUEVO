# Project figures

Edit the photos, callouts and diagrams in [NUEVO figures](NUEVO-figures.pptx). Export slides 2–5 and 7–19 as PNG at 1920 × 1080 or higher. Convert slides 8–12 to WebP after export. Check the pointers and compare the diagrams with their linked examples before replacing an image.

| Slide | Export | Source |
| --- | --- | --- |
| 2 | [controller.png](controller.png) | [Mechanical assembly](../../hardware/mechanical/README.md), PCB component named `PCB_Rev_B v1`. The mounting plate is hidden. |
| 3 | [dashboard.png](dashboard.png) | Dashboard capture with firmware 0.9.7. The displayed voltages are example readings. |
| 4 | [power-rev-b.png](power-rev-b.png) | Power section of an assembled board. Check the [Rev. B schematic](../../hardware/nuevo-board/rev-b/schematic/SCH_Schematic1_2026-02-13.pdf) before changing labels. |
| 5 | [servo-power.png](servo-power.png) | Servo jumper location and the V+ row on the installed PCA9685 module. |
| 6 | [student-robots.webp](student-robots.webp) | [UCLA MAE 162 Class of 2026](https://pochihh.github.io/ucla-162-gallery/). Select all seven photos and use **Save as Picture** to export a transparent PNG. Convert it to WebP with transparency preserved. |
| 7 | [system_architecture.png](system_architecture.png) | [Rev. B board](../../hardware/nuevo-board/rev-b/README.md), [ROS 2 nodes](../../ros2_ws/README.md) and [Pi–Mega communication](../reference/architecture.md). |
| 8 | [buttons-limits.webp](buttons-limits.webp) | Rev. B buttons, LEDs and switch headers. [Shared inputs](../../firmware/arduino/src/pins.h). |
| 9 | [a4988-setup.webp](a4988-setup.webp) | STP1 and the A4988 pinout. Check the [Rev. C](../../hardware/nuevo-board/rev-c/README.md) StepperDrive sheet for the four jumper pairs. |
| 10 | [stepper-wiring.webp](stepper-wiring.webp) | STP1 viewed from above and the motor plug viewed from the contact windows. |
| 11 | [servo-channels.webp](servo-channels.webp) | PCA9685 channel 0, channel 15 and the three rows of pins. |
| 12 | [dc-motor-encoder.webp](dc-motor-encoder.webp) | M1 and M2 driver photo and M1 encoder footprint from the [Rev. B layout](../../hardware/nuevo-board/rev-b/layout/PCB_PCB1_1_2026-02-13.pdf). |
| 13 | [fork-and-clones.png](fork-and-clones.png) | [One GitHub fork and two clones](../guides/git.md) for the laptop and Pi. |
| 14 | [wheel-measurements.png](wheel-measurements.png) | The four dimensions in the [reference robot profile](../../robots/reference.yaml). |
| 15 | [led-states.png](led-states.png) | [Example 06](../../programs/examples/06_state_machine.py) and its shared loop limit. |
| 16 | [drive-states.png](drive-states.png) | [Example 09](../../programs/examples/09_path_following.py) from `waiting` to `done`. |
| 17 | [route-waypoints.png](route-waypoints.png) | The four floor marks in [example 09](../../programs/examples/09_path_following.py), in millimetres. |
| 18 | [lidar-mount.png](lidar-mount.png) | [Tutorial 9](../tutorials/09-navigation.md#3-tell-the-robot-where-its-scanner-is) and the [robot coordinate convention](../reference/coordinates.md). The offsets illustrate a sample installation. |
| 19 | [station-timing.png](station-timing.png) | LED and servo commands after the drive in [example 13](../../programs/examples/13_station_signal.py). |

The [pose diagram](robot-pose.png) in [Tutorial 7](../tutorials/07-first-drive.md) is a cropped export of slide 1 of the separate teaching deck `robot_coordinates.pptx`. The LiDAR diagram adapts the axes from slides 2 and 3 of that deck to the field names in [my_robot.yaml](../../robots/my_robot.yaml).
