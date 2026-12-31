from robot.student import Robot


def run(robot: Robot):
    robot.system.start()
    robot.odometry.reset()
    print("Start", robot.odometry.pose())
    robot.drive.forward(200)
    x, y, heading = robot.odometry.pose()
    print(f"x = {x:.0f} mm, y = {y:.0f} mm, heading = {heading:.1f}°")
