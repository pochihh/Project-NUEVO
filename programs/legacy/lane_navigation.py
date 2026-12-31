"""Previous lane-switching mission, retained for the internal planner."""

import math
import time

import numpy as np
from robot.algorithms.path_planner import (
    PurePursuitPlannerWithAvoidance,
    densify_polyline,
)
from robot.internal.constants import DEFAULT_FSM_HZ
from robot.internal.hardware import LED, Button


def run(robot):
    robot.system.start()
    robot.odometry.reset()
    path = densify_polyline([(300, 0), (300, 2500), (1300, 2500)], spacing=400.0)
    planner = PurePursuitPlannerWithAvoidance(
        lookahead_distance=100.0,
        max_linear_speed=140.0,
        max_angular_speed=1.5,
        goal_tolerance=20.0,
        obstacles_range=450.0,
        view_angle=math.radians(70.0),
        safe_dist=250.0,
        avoidance_delay=150,
        alpha_Ld=0.7,
        offset=270.0,
        lane_width=500.0,
        obstacle_avoidance=True,
        x_L=300.0,
    )
    planner.set_path(path)
    print("Press button 1 to drive, button 2 to stop.", flush=True)
    robot.leds.set(LED.GREEN, 0)
    robot.leds.set(LED.ORANGE, 255)
    moving = False
    period = 1.0 / DEFAULT_FSM_HZ
    while robot.ok():
        started = time.monotonic()
        if robot.buttons.pressed(Button.BTN_2):
            return
        if not moving and robot.buttons.was_pressed(Button.BTN_1):
            moving = True
            robot.leds.set(LED.ORANGE, 0)
            robot.leds.set(LED.GREEN, 255)
        if moving:
            x, y, heading = robot.odometry.pose()
            points = np.asarray(robot.lidar.points()).reshape(-1, 2)
            v, w = planner.compute_velocity((x, y, math.radians(heading)), points)
            if planner.TargetReached(planner.remaining_path, x, y):
                robot.drive.stop()
                return
            robot.drive.set_velocity(v, math.degrees(w))
        robot.sleep(max(0, period - (time.monotonic() - started)))
