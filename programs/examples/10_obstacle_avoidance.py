from robot import Robot


def run(robot: Robot):
    robot.system.start()
    robot.odometry.reset()
    robot.navigation.navigate_to(x_mm=-500, y_mm=500)
    print("Final pose", robot.navigation.pose())
