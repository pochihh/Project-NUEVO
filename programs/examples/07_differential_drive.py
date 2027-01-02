from robot import Robot


def run(robot: Robot):
    robot.system.start()
    robot.drive.move(300)
    robot.drive.turn(90)
    print("Final pose", robot.odometry.pose())
