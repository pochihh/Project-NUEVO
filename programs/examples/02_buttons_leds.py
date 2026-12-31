from robot.student import Robot


def run(robot: Robot):
    robot.system.start()
    print("Hold button 1 to light the green LED.")
    try:
        for _ in range(50):
            pressed = robot.buttons.pressed(1)
            robot.leds.set(1, 255 if pressed else 0)
            print("Pressed" if pressed else "Released")
            robot.sleep(0.1)
    finally:
        robot.leds.set(1, 0)
