from robot.student import Robot


def run(robot: Robot):
    print(f"Hello, {robot.config.name}!")
    for _ in range(5):
        print(robot.system.state, robot.system.uptime_ms, "ms", flush=True)
        robot.sleep(1)
