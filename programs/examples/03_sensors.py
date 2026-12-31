from math import hypot

from robot.student import Robot


def run(robot: Robot):
    for _ in range(5):
        if robot.lidar.active():
            distances = [hypot(x, y) for x, y in robot.lidar.points()]
            print(f"Nearest return {min(distances):.0f} mm" if distances else "Clear scan")
        else:
            print("Waiting for /scan")
        robot.sleep(1)
