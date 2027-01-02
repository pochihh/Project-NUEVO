from robot import Robot


def run(robot: Robot):
    if robot.buttons.pressed(1) or robot.buttons.was_pressed(1):
        print("Release button 1 and run again.")
        return
    print("IDLE. Tap button 1 within 30 seconds. Ctrl+C stops the drive.", flush=True)
    if not robot.buttons.wait_for(1, timeout_s=30):
        return
    # wait_for also accepts a held button. Require a new press.
    if not robot.buttons.was_pressed(1):
        return

    print("Release the button and step clear. Starting in two seconds.", flush=True)
    robot.sleep(2)
    if not robot.ok() or robot.buttons.pressed(1):
        return
    if robot.buttons.pressed(2) or robot.buttons.was_pressed(2):
        return

    robot.system.start()
    robot.odometry.reset()
    robot.navigation.navigate_to(x_mm=-500, y_mm=500)
    print("Final pose", robot.navigation.pose())
