from robot.student import Robot


def run(robot: Robot):
    robot.system.start()
    state = "waiting"
    print("Press button 1 to turn on the LED, then button 2 to finish.")
    try:
        for _ in range(100):
            if state == "waiting" and robot.buttons.was_pressed(1):
                robot.leds.set(1, 255)
                state = "lit"
                print(state)
            elif state == "lit" and robot.buttons.pressed(2):
                break
            robot.sleep(0.1)
    finally:
        robot.leds.set(1, 0)
