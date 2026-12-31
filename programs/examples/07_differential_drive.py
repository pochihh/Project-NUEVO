from robot.student import Robot


def run(robot: Robot):
    robot.system.start()
    robot.drive.forward(300)
    robot.drive.turn(90)
    print("Final pose", robot.odometry.pose())
