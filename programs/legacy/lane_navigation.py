"""Previous lane-switching mission, retained for the internal planner."""
import math
import time

from robot.hardware_map import Button, DEFAULT_FSM_HZ, LED
from robot.util import densify_polyline


def run(student):
    student.system.start()
    student.odometry.reset()
    robot = student._controller
    path = densify_polyline([(300, 0), (300, 2500), (1300, 2500)], spacing=400.0)
    robot._nav_follow_pp_path(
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
    robot.planner.set_path(path)
    print("Press button 1 to drive, button 2 to stop.", flush=True)
    student.leds.set(LED.GREEN, 0)
    student.leds.set(LED.ORANGE, 255)
    moving = False
    period = 1.0 / DEFAULT_FSM_HZ
    while student.ok():
        started = time.monotonic()
        if student.buttons.pressed(Button.BTN_2):
            return
        if not moving and student.buttons.was_pressed(Button.BTN_1):
            moving = True
            student.leds.set(LED.ORANGE, 0)
            student.leds.set(LED.GREEN, 255)
        if moving:
            student.odometry.pose()
            if not student.lidar.active():
                raise RuntimeError("Lane navigation requires LiDAR.")
            if robot._nav_follow_pp_path_loop() == "IDLE":
                return
        student.sleep(max(0, period - (time.monotonic() - started)))
