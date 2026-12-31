from robot.student import Robot


def run(robot: Robot):
    while robot.ok():
        print(f"Uptime {robot.system.uptime_ms} ms", flush=True)
        robot.sleep(1)
