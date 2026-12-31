from robot.student import Robot


def run(robot: Robot):
    robot.system.start()
    try:
        robot.servos.set_angle(1, 90)
        robot.sleep(1)
    finally:
        robot.servos.disable(1)
    robot.steppers.move(1, 200)
