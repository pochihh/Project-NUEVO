from robot.student import Robot


def run(robot: Robot):
    path = [(0, 0), (0, 300), (150, 450), (350, 450)]
    robot.system.start()
    robot.odometry.reset()
    robot.navigation.follow_path(path)
    print("Final pose", robot.navigation.pose())
