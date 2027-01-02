from robot import Robot


def run(robot: Robot):
    robot.system.start()
    try:
        for angle in (90, 99, 90):
            print("Servo 1 target", angle, flush=True)
            robot.servos.set_angle(1, angle)
            robot.sleep(1)
    finally:
        robot.servos.disable(1)
