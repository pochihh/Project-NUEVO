from __future__ import annotations

import math
import time

from robot.internal.constants import DEFAULT_NAV_HZ
from robot.internal.hardware import (
    require_finite_float,
    require_positive_float,
)

from . import Component
from .navigation import MotionHandle, _wrap_angle


class Drive(Component):
    _SHUTDOWN_SETTLE_S = 0.1

    def forward(self, distance_mm: float, speed_mm_s: float = 100, timeout_s: float = 10) -> None:
        require_positive_float("speed_mm_s", speed_mm_s)
        self._robot.navigation._move(
            self._move_forward, distance_mm, speed_mm_s, 10, timeout_s=timeout_s
        )

    def turn(self, angle_deg: float, timeout_s: float = 10) -> None:
        require_finite_float("angle_deg", angle_deg)
        self._robot.navigation._move(self._turn_by, angle_deg, timeout_s=timeout_s)

    def stop(self) -> None:
        self._robot.system._require_running()
        self._stop()

    def set_velocity(self, linear_mm_s: float, angular_deg_s: float) -> None:
        self._robot.system._require_running()
        linear = require_finite_float("linear_mm_s", linear_mm_s)
        angular = require_finite_float("angular_deg_s", angular_deg_s)
        self._set_velocity(linear, angular)

    def _set_velocity(self, linear: float, angular_deg_s: float) -> None:
        """
        Body-frame velocity command.
          linear        — forward speed in user units/s
          angular_deg_s — rotation rate in degrees/s (CCW positive)
        """
        linear_mm = linear * self._robot._unit.value
        angular_rad_s = math.radians(angular_deg_s)
        self._send_body_velocity_mm(linear_mm, angular_rad_s)

    def _stop(self) -> None:
        """Zero velocity on both drive motors. Firmware stays in RUNNING state."""
        self._robot.motors._send_motor_velocity_mm(self._robot.config.drive.left.motor, 0.0)
        self._robot.motors._send_motor_velocity_mm(self._robot.config.drive.right.motor, 0.0)

    def _disable_drive_motors(self) -> None:
        """Disable the currently configured drive motors."""
        drive = self._robot.config.drive
        for wheel in (drive.left, drive.right):
            self._robot.motors._disable_motor(wheel.motor)

    def _stop_drive(self) -> None:
        self._robot.navigation._cancel_motion()
        self._stop()
        time.sleep(self._SHUTDOWN_SETTLE_S)
        self._disable_drive_motors()
        time.sleep(self._SHUTDOWN_SETTLE_S)

    def _move_forward(
        self,
        distance: float,
        velocity: float,
        tolerance: float,
        blocking: bool = True,
        timeout: float = None,
    ) -> MotionHandle:
        """Drive straight forward by distance along the robot's current heading."""
        distance = require_positive_float("distance", distance)
        dist_mm = distance * self._robot._unit.value
        vel_mm = velocity * self._robot._unit.value
        tol_mm = tolerance * self._robot._unit.value

        def target():
            self._nav_drive_straight(dist_mm, vel_mm, tol_mm)

        return self._robot.navigation._start_nav(target, blocking, timeout)

    def _move_backward(
        self,
        distance: float,
        velocity: float,
        tolerance: float,
        blocking: bool = True,
        timeout: float = None,
    ) -> MotionHandle:
        """Drive straight backward by distance along the robot's current heading."""
        distance = require_positive_float("distance", distance)
        dist_mm = distance * self._robot._unit.value
        vel_mm = velocity * self._robot._unit.value
        tol_mm = tolerance * self._robot._unit.value

        def target():
            self._nav_drive_straight(-dist_mm, vel_mm, tol_mm)

        return self._robot.navigation._start_nav(target, blocking, timeout)

    def _turn_to(
        self,
        angle_deg: float,
        blocking: bool = True,
        tolerance_deg: float = 2.0,
        timeout: float = None,
    ) -> MotionHandle:
        """
        Rotate to an absolute heading. Firmware must be in RUNNING state.
        angle_deg is in degrees (CCW positive, same convention as the firmware).

        Always returns a MotionHandle.
        """
        target_rad = math.radians(angle_deg)
        tol_rad = math.radians(tolerance_deg)

        def target():
            self._turn_to_heading(target_rad, tol_rad, max_angular_rad=1.0)

        return self._robot.navigation._start_nav(target, blocking, timeout)

    def _turn_by(
        self,
        delta_deg: float,
        blocking: bool = True,
        tolerance_deg: float = 2.0,
        timeout: float = None,
    ) -> MotionHandle:
        """Rotate by delta_deg relative to current heading."""
        _, _, cur_deg = self._robot.odometry._get_pose()
        return self._turn_to(
            cur_deg + delta_deg, blocking=blocking, tolerance_deg=tolerance_deg, timeout=timeout
        )

    def _nav_drive_straight(
        self,
        signed_distance_mm: float,
        velocity_mm: float,
        tolerance_mm: float,
        heading_kp: float = 3.0,
        update_hz: float = float(DEFAULT_NAV_HZ),
    ) -> None:
        """
        Navigation thread body: drive straight along the heading at call time.

        Uses a P-controller on heading error to resist drift — no path planner,
        no lookahead, no steering toward a world-frame target.  This guarantees
        the robot reverses straight back rather than arcing toward a goal point.

        signed_distance_mm > 0 → forward, < 0 → backward.
        velocity_mm is always positive; direction is taken from the sign.
        """
        x0_mm, y0_mm, theta0_rad = self._robot.odometry._get_pose_mm()
        direction = 1 if signed_distance_mm >= 0 else -1
        dt = 1.0 / update_hz

        while not self._robot.navigation._nav_cancel.is_set():
            x_mm, y_mm, theta_rad = self._robot.odometry._get_pose_mm()

            # Signed distance traveled along the initial heading axis
            traveled = (x_mm - x0_mm) * math.cos(theta0_rad) + (y_mm - y0_mm) * math.sin(theta0_rad)
            remaining = signed_distance_mm - traveled

            if abs(remaining) <= tolerance_mm:
                self._stop()
                return

            # Heading error: positive when robot has turned CCW from the initial heading
            heading_err = _wrap_angle(theta0_rad - theta_rad)

            # Use the same heading correction sign for forward and reverse travel.
            # If the robot has drifted CCW from the launch heading, it should turn
            # back CW regardless of whether it is moving forward or backward.
            angular = heading_kp * heading_err

            # Decelerate smoothly within 3× tolerance, but keep enough speed to move.
            speed = min(velocity_mm, max(velocity_mm * 0.25, abs(remaining) * 2.0))
            linear = direction * speed

            self._send_body_velocity_mm(linear, angular)
            if not self._robot.navigation._sleep_with_cancel(dt):
                break

        self._stop()

    def _turn_to_heading(
        self,
        target_rad: float,
        tolerance_rad: float,
        max_angular_rad: float = 2.0,
        update_hz: float = float(DEFAULT_NAV_HZ),
    ) -> None:
        """Navigation thread body: rotate to target_rad in place."""
        dt = 1.0 / update_hz
        while not self._robot.navigation._nav_cancel.is_set():
            _, _, theta_rad = self._robot.odometry._get_pose_mm()
            error = _wrap_angle(target_rad - theta_rad)
            if abs(error) < tolerance_rad:
                self._stop()
                return
            angular = max(-max_angular_rad, min(max_angular_rad, error * 3.0))
            self._send_body_velocity_mm(0.0, angular)
            if not self._robot.navigation._sleep_with_cancel(dt):
                break
        self._stop()

    def _send_body_velocity_mm(self, linear_mm_s: float, angular_rad_s: float) -> None:
        drive = self._robot.config.drive
        if linear_mm_s or angular_rad_s:
            self._robot.motors._ensure_drive_motors_enabled()
        turn = angular_rad_s * drive.wheel_spacing_mm / 2
        for wheel, speed in ((drive.left, linear_mm_s - turn), (drive.right, linear_mm_s + turn)):
            self._robot.motors._send_motor_velocity_mm(
                wheel.motor, -speed if wheel.inverted else speed
            )
