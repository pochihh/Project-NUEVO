from robot import Robot


def run(robot: Robot):
    motor = robot.config.drive.left.motor
    robot.system.start()
    try:
        robot.motors.set_rpm(motor, 12)
        robot.sleep(0.3)
    finally:
        robot.motors.disable(motor)
