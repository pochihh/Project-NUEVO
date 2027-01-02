import math
import time

from robot import Robot
from robot.algorithms.path_planner import PurePursuitPlanner, densify_polyline

PATH_CONTROL_POINTS = [(0, 0), (0, 300), (150, 450), (350, 450)]
LOOKAHEAD_MM = 120
ADVANCE_RADIUS_MM = 80
VELOCITY_MM_S = 100


def run(robot: Robot):
    for value in (LOOKAHEAD_MM, ADVANCE_RADIUS_MM, VELOCITY_MM_S):
        if not math.isfinite(value) or value <= 0:
            raise ValueError("Use positive, finite distances and speed.")
    path = densify_polyline(PATH_CONTROL_POINTS, spacing=50)
    planner = PurePursuitPlanner(lookahead_dist=LOOKAHEAD_MM, max_angular=1.5)

    if robot.buttons.pressed(1) or robot.buttons.was_pressed(1):
        print("Release button 1 and run again.")
        return

    state = "waiting"
    print("IDLE. Press and release button 1 within 30 seconds. Button 2 cancels.", flush=True)
    deadline = time.monotonic() + 30
    try:
        while robot.ok():
            if robot.buttons.pressed(2) or robot.buttons.was_pressed(2):
                print("Cancelled by button 2.")
                return

            now = time.monotonic()
            if state in ("waiting", "pressed") and now >= deadline:
                print("No start request. Staying idle.")
                return

            if state == "waiting" and robot.buttons.was_pressed(1):
                state = "pressed"
            elif state == "pressed" and not robot.buttons.pressed(1):
                print("Step clear. Starting in two seconds.", flush=True)
                state = "countdown"
                deadline = now + 2
            elif state == "countdown" and now >= deadline:
                robot.system.start()
                robot.odometry.reset()
                state = "moving"
                deadline = time.monotonic() + 30
                print("MOVING. Start pose", robot.navigation.pose(), flush=True)
            elif state == "moving":
                if now >= deadline:
                    raise TimeoutError("Path timed out.")
                x, y, heading_deg = robot.navigation.pose()

                # Drop nearby intermediate points. Keep the final point until arrival.
                while len(path) > 1 and math.dist((x, y), path[0]) <= ADVANCE_RADIUS_MM:
                    path.pop(0)
                if len(path) == 1 and math.dist((x, y), path[0]) <= 25:
                    state = "done"
                    break

                # The planner uses radians. The Robot API uses degrees.
                pose = (x, y, math.radians(heading_deg))
                v, omega = planner.compute_velocity(pose, path, VELOCITY_MM_S)
                robot.drive.set_velocity(v, math.degrees(omega))

            robot.sleep(1 / 25)
    finally:
        if state in ("moving", "done"):
            robot.drive.stop()

    if state == "done":
        print("DONE. Final pose", robot.navigation.pose(), flush=True)
