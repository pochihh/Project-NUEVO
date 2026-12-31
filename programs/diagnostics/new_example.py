"""Navigate to a point using artificial potential fields and stream the LiDAR map."""

import math
import time

import numpy as np
from robot import Robot
from robot.algorithms.path_planner import APFPlanner

GOAL_MM = (1000.0, 0.0)
GOAL_THRESHOLD_MM = 60.0


def run(robot: Robot) -> None:
    planner = APFPlanner(
        attraction_gain=1.0,
        repulsion_gain=800.0,
        repulsion_range=400.0,
        max_linear=150.0,
        max_angular=1.8,
        heading_gain=2.0,
        goal_tolerance=GOAL_THRESHOLD_MM,
        robot_front_mm=robot.config.chassis.length_mm,
        robot_rear_mm=0.0,
        robot_half_width_mm=robot.config.chassis.width_mm / 2,
    )
    robot.system.start()
    robot.odometry.reset()
    robot.lidar.start_lidar_world_publisher()
    deadline = time.monotonic() + 30
    while robot.ok():
        x, y, heading = robot.navigation.pose()
        if math.dist((x, y), GOAL_MM) <= GOAL_THRESHOLD_MM:
            robot.drive.stop()
            print(f"Reached goal at ({x:.0f}, {y:.0f}) mm", flush=True)
            return
        if time.monotonic() >= deadline:
            raise TimeoutError("Could not reach the goal in 30 seconds.")
        if not robot.lidar.active():
            raise RuntimeError("Navigation requires live LiDAR.")
        tracks = robot.lidar.get_obstacle_tracks(include_unconfirmed=True)
        obstacles = np.asarray([(t["x"], t["y"], t["radius"]) for t in tracks]).reshape(-1, 3)
        v, w = planner.navigate_to_goal((x, y, math.radians(heading)), GOAL_MM, obstacles)
        robot.drive.set_velocity(v, math.degrees(w))
        robot.sleep(0.1)
