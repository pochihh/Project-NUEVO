from robot import Robot


def wait_for_start(robot: Robot):
    if robot.buttons.pressed(1) or robot.buttons.was_pressed(1):
        print("Release button 1 and run again.")
        return False
    state = "waiting"
    print("Press and release button 1 within 10 seconds.", flush=True)
    for _ in range(100):
        if state == "waiting" and robot.buttons.was_pressed(1):
            state = "pressed"
        elif state == "pressed" and not robot.buttons.pressed(1):
            return True
        robot.sleep(0.1)
    return False


def run(robot: Robot):
    if not wait_for_start(robot):
        print("No start request. Staying idle.")
        return

    print("Clear the route. Driving in two seconds.", flush=True)
    robot.sleep(2)
    if not robot.ok() or robot.buttons.pressed(2) or robot.buttons.was_pressed(2):
        return
    robot.system.start()
    robot.drive.move(200, speed_mm_s=60, timeout_s=6)
    robot.sleep(0.5)

    if robot.buttons.pressed(2) or robot.buttons.was_pressed(2):
        return
    print("Signalling at the station.", flush=True)
    try:
        robot.leds.set(1, 255)
        for angle in (90, 99, 90):
            if robot.buttons.pressed(2) or robot.buttons.was_pressed(2):
                return
            robot.servos.set_angle(1, angle)
            robot.sleep(1)
    finally:
        robot.servos.disable(1)
        robot.leds.set(1, 0)
