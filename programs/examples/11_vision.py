from robot.student import Robot


def run(robot: Robot):
    robot.vision.enable()
    for _ in range(5):
        if robot.vision.active():
            print([item["class_name"] for item in robot.vision.detections()])
        else:
            print("Waiting for vision detections")
        robot.sleep(1)
