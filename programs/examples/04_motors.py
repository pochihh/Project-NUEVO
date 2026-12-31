from robot.student import Robot


def run(robot: Robot):
    motor = robot.config.drive.left.motor
    robot.system.start()
    try:
        robot.motors.set_velocity(motor, 50)
        robot.sleep(0.3)
    finally:
        robot.motors.disable(motor)
