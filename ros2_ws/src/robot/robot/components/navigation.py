from __future__ import annotations

import math
import threading
import time

from bridge_interfaces.msg import (
    VirtualTarget,
)

from robot.internal.constants import DEFAULT_NAV_HZ
from robot.internal.hardware import (
    require_finite_float,
    require_positive_float,
)

from . import Component


class MotionHandle:
    """Completion of a navigation worker after it releases the motion slot."""

    def __init__(self, finished_event: threading.Event, cancel_event: threading.Event) -> None:
        self._finished = finished_event
        self._cancel = cancel_event

    def wait(self, timeout: float = None) -> bool:
        """Block until motion finishes. Returns True if finished before timeout."""
        return self._finished.wait(timeout=timeout)

    def is_finished(self) -> bool:
        """Non-blocking poll. Returns True once the motion slot is released."""
        return self._finished.is_set()

    def is_done(self) -> bool:
        """Backward-compatible alias for is_finished()."""
        return self.is_finished()

    def cancel(self) -> None:
        """Abort this motion command. The robot will stop."""
        self._cancel.set()


def _dist2d(x1: float, y1: float, x2: float, y2: float) -> float:
    return math.hypot(x2 - x1, y2 - y1)


def _wrap_angle(a: float) -> float:
    """Wrap angle to [−π, π]."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Navigation(Component):
    APF_MAX_PLANNER_TRACKS: int = 6
    APF_TRACK_INPUT_MARGIN_MM: float = 150.0
    LAPF_MAX_PLANNER_TRACKS: int = 6
    LAPF_LEASH_LENGTH_MM: float = 400.0
    LAPF_LEASH_HALF_ANGLE_DEG: float = 60.0
    LAPF_TARGET_SPEED_MM_S: float = 200.0
    LAPF_REPULSION_RANGE_MM: float = 700.0
    LAPF_REPULSION_GAIN: float = 800.0
    LAPF_ATTRACTION_GAIN: float = 1.0
    LAPF_FORCE_EMA_ALPHA: float = 0.35
    LAPF_INFLATION_MARGIN_MM: float = 200.0

    def __init__(self, robot):
        super().__init__(robot)
        self._virtual_target_mm: tuple[float, float] | None = None
        self._nav_lock: threading.Lock = threading.Lock()
        self._nav_thread: threading.Thread = None
        self._nav_cancel: threading.Event = threading.Event()
        self._nav_done: threading.Event = threading.Event()
        self._nav_error = None

    def pose(self) -> tuple[float, float, float]:
        self._robot.odometry._require_pose()
        return self._robot.odometry._get_pose()

    def follow_path(
        self,
        waypoints_mm: list[tuple[float, float]],
        speed_mm_s: float = 100,
        timeout_s: float = 30,
    ) -> None:
        require_positive_float("speed_mm_s", speed_mm_s)
        for x, y in waypoints_mm:
            require_finite_float("x_mm", x)
            require_finite_float("y_mm", y)
        self._move(
            self._purepursuit_follow_path,
            waypoints_mm,
            speed_mm_s,
            150,
            25,
            advance_radius=150,
            timeout_s=timeout_s,
        )

    def avoid_to(
        self, x_mm: float, y_mm: float, speed_mm_s: float = 100, timeout_s: float = 30
    ) -> None:
        require_positive_float("speed_mm_s", speed_mm_s)
        require_finite_float("x_mm", x_mm)
        require_finite_float("y_mm", y_mm)
        self._move(self._lapf_to_goal, x_mm, y_mm, speed_mm_s, 25, timeout_s=timeout_s, lidar=True)

    def _move(self, command, *args, timeout_s, lidar=False, **options):
        self._robot.system._require_running()
        timeout_s = require_positive_float("timeout_s", timeout_s)
        deadline = time.monotonic() + timeout_s

        def check():
            self._robot.system._require_running()
            if time.monotonic() >= deadline:
                raise TimeoutError("Motion timed out.")
            self._robot.odometry._require_pose()
            if lidar and not self._robot.lidar.active():
                raise RuntimeError("Obstacle avoidance requires live /scan data.")

        if not self._robot.odometry._pose_time:
            self._robot.odometry.wait_for_pose_update(timeout=min(timeout_s, 1.0))
        check()
        try:
            handle = command(*args, blocking=False, **options)
            while not handle.wait(0.05):
                check()
            if self._nav_error:
                raise RuntimeError("Motion failed.") from self._nav_error
            check()
        except BaseException:
            self._cancel_motion()
            self._robot.drive._stop()
            raise

    def get_virtual_target(self) -> tuple[float, float] | None:
        """Return the current leashed APF virtual target in the active user unit."""
        with self._lock:
            target = self._virtual_target_mm
        if target is None:
            return None
        scale = self._robot._unit.value
        return float(target[0]) / scale, float(target[1]) / scale

    def _move_to(
        self,
        x: float,
        y: float,
        velocity: float,
        tolerance: float,
        blocking: bool = True,
        timeout: float = None,
    ) -> MotionHandle:
        """
        Navigate to (x, y) at the given speed using pure-pursuit steering.

        Always returns a MotionHandle.
        blocking=True waits before returning the handle.
        """
        x_mm = x * self._robot._unit.value
        y_mm = y * self._robot._unit.value
        vel_mm = velocity * self._robot._unit.value
        tol_mm = tolerance * self._robot._unit.value
        lookahead_mm = max(tol_mm * 2.0, 100.0)

        def target():
            self._nav_follow_purepursuit_path(
                [(x_mm, y_mm)], vel_mm, lookahead_mm, tol_mm, tol_mm, 2.0
            )

        return self._start_nav(target, blocking, timeout)

    def _move_by(
        self,
        dx: float,
        dy: float,
        velocity: float,
        tolerance: float,
        blocking: bool = True,
        timeout: float = None,
    ) -> MotionHandle:
        """Navigate by (dx, dy) relative to current pose."""
        cur_x, cur_y, _ = self._robot.odometry._get_pose()
        return self._move_to(
            cur_x + dx,
            cur_y + dy,
            velocity,
            blocking=blocking,
            tolerance=tolerance,
            timeout=timeout,
        )

    def _purepursuit_follow_path(
        self,
        waypoints: list[tuple[float, float]],
        velocity: float,
        lookahead: float,
        tolerance: float,
        blocking: bool = True,
        max_angular_rad_s: float = 1.0,
        timeout: float = None,
        *,
        advance_radius: float | None = None,
    ) -> MotionHandle:
        """
        Follow an ordered waypoint path with pure pursuit.

        waypoints           — [(x, y), ...] in the current user unit system
        velocity            — maximum forward speed in user units/s
        lookahead           — lookahead distance in user units
        tolerance           — goal tolerance in user units
        advance_radius      — optional intermediate waypoint acceptance radius
                              in user units; defaults to tolerance
        max_angular_rad_s   — angular-rate clamp in rad/s

        Always returns a MotionHandle.
        """
        if not waypoints:
            raise ValueError("waypoints must not be empty")

        path_mm = [
            (float(x) * self._robot._unit.value, float(y) * self._robot._unit.value)
            for x, y in waypoints
        ]
        vel_mm = float(velocity) * self._robot._unit.value
        lookahead_mm = float(lookahead) * self._robot._unit.value
        tolerance_mm = float(tolerance) * self._robot._unit.value
        advance_radius_mm = (
            tolerance_mm
            if advance_radius is None
            else float(advance_radius) * self._robot._unit.value
        )
        max_angular = float(max_angular_rad_s)

        def target():
            self._nav_follow_purepursuit_path(
                path_mm, vel_mm, lookahead_mm, advance_radius_mm, tolerance_mm, max_angular
            )

        return self._start_nav(target, blocking, timeout)

    def _apf_follow_path(
        self,
        waypoints: list[tuple[float, float]],
        velocity: float,
        lookahead: float,
        tolerance: float,
        repulsion_range: float,
        blocking: bool = True,
        max_angular_rad_s: float = 1.0,
        repulsion_gain: float = 500.0,
        timeout: float = None,
        *,
        advance_radius: float | None = None,
    ) -> MotionHandle:
        """Follow waypoints using the configured chassis footprint and tracked disks."""
        if not waypoints:
            raise ValueError("waypoints must not be empty")

        path_mm = [
            (float(x) * self._robot._unit.value, float(y) * self._robot._unit.value)
            for x, y in waypoints
        ]
        vel_mm = float(velocity) * self._robot._unit.value
        lookahead_mm = float(lookahead) * self._robot._unit.value
        tolerance_mm = float(tolerance) * self._robot._unit.value
        advance_radius_mm = (
            tolerance_mm
            if advance_radius is None
            else float(advance_radius) * self._robot._unit.value
        )
        repulsion_range_mm = float(repulsion_range) * self._robot._unit.value
        max_angular = float(max_angular_rad_s)
        repulsion_gain = float(repulsion_gain)
        chassis = self._robot.config.chassis

        def target():
            self._nav_follow_apf_path(
                path_mm,
                vel_mm,
                lookahead_mm,
                advance_radius_mm,
                tolerance_mm,
                repulsion_range_mm,
                max_angular,
                repulsion_gain,
                chassis.length_mm,
                0.0,
                chassis.width_mm / 2,
            )

        return self._start_nav(target, blocking, timeout)

    def _lapf_to_goal(
        self,
        x: float,
        y: float,
        velocity: float,
        tolerance: float,
        leash_length_mm: float | None = None,
        repulsion_range_mm: float | None = None,
        target_speed_mm_s: float | None = None,
        blocking: bool = True,
        max_angular_rad_s: float = 1.0,
        repulsion_gain: float | None = None,
        attraction_gain: float | None = None,
        force_ema_alpha: float | None = None,
        inflation_margin_mm: float | None = None,
        leash_half_angle_deg: float | None = None,
        timeout: float = None,
    ) -> MotionHandle:
        """
        Navigate to one goal using a leashed APF virtual target.

        The virtual target runs a point-based APF simulation in world frame,
        constrained to remain inside a forward leash cone relative to the robot.
        The real robot tracks that moving target with a single-point
        pure-pursuit-derived controller.
        """
        goal_x_mm = float(x) * self._robot._unit.value
        goal_y_mm = float(y) * self._robot._unit.value
        vel_mm = float(velocity) * self._robot._unit.value
        tolerance_mm = float(tolerance) * self._robot._unit.value
        leash_length_mm = float(
            self.LAPF_LEASH_LENGTH_MM if leash_length_mm is None else leash_length_mm
        )
        repulsion_range_mm = float(
            self.LAPF_REPULSION_RANGE_MM if repulsion_range_mm is None else repulsion_range_mm
        )
        target_speed_mm_s = float(
            self.LAPF_TARGET_SPEED_MM_S if target_speed_mm_s is None else target_speed_mm_s
        )
        max_angular = float(max_angular_rad_s)
        repulsion_gain = float(
            self.LAPF_REPULSION_GAIN if repulsion_gain is None else repulsion_gain
        )
        attraction_gain = float(
            self.LAPF_ATTRACTION_GAIN if attraction_gain is None else attraction_gain
        )
        force_ema_alpha = float(
            self.LAPF_FORCE_EMA_ALPHA if force_ema_alpha is None else force_ema_alpha
        )
        inflation_margin_mm = float(
            self.LAPF_INFLATION_MARGIN_MM if inflation_margin_mm is None else inflation_margin_mm
        )
        leash_half_angle_deg = float(
            self.LAPF_LEASH_HALF_ANGLE_DEG if leash_half_angle_deg is None else leash_half_angle_deg
        )

        def target():
            self._nav_lapf_to_goal(
                (goal_x_mm, goal_y_mm),
                vel_mm,
                tolerance_mm,
                leash_length_mm,
                repulsion_range_mm,
                target_speed_mm_s,
                max_angular,
                repulsion_gain,
                attraction_gain,
                force_ema_alpha,
                inflation_margin_mm,
                leash_half_angle_deg,
            )

        return self._start_nav(target, blocking, timeout)

    def _is_moving(self) -> bool:
        """True if a navigation command is active."""
        with self._nav_lock:
            nav_thread = self._nav_thread
        return nav_thread is not None and nav_thread.is_alive()

    def _cancel_motion(self) -> None:
        """Abort any active navigation command. The robot stops."""
        self._nav_cancel.set()
        with self._nav_lock:
            nav_thread = self._nav_thread

        if nav_thread is not None:
            nav_thread.join(timeout=1.0)
            if nav_thread.is_alive():
                return

        with self._nav_lock:
            if self._nav_thread is nav_thread:
                self._nav_thread = None
        self._nav_cancel.clear()

    def _start_nav(self, target_fn, blocking: bool, timeout: float) -> MotionHandle:
        """Start a new navigation thread. Only one base-motion command may run at a time."""
        with self._nav_lock:
            if self._nav_thread is not None and self._nav_thread.is_alive():
                raise RuntimeError("Another motion is still running")
            self._nav_done.clear()
            self._nav_error = None
            self._nav_cancel.clear()
        self._set_virtual_target_world_mm(None)

        def runner() -> None:
            try:
                target_fn()
            except Exception as exc:
                self._nav_error = exc
                self._ros.node.get_logger().error(f"motion thread failed: {exc}")
                try:
                    self._robot.drive._stop()
                except Exception:
                    pass
            finally:
                self._set_virtual_target_world_mm(None)
                with self._nav_lock:
                    if self._nav_thread is threading.current_thread():
                        self._nav_thread = None
                self._nav_done.set()

        nav_thread = threading.Thread(target=runner, daemon=True)
        with self._nav_lock:
            self._nav_thread = nav_thread
        nav_thread.start()
        handle = MotionHandle(self._nav_done, self._nav_cancel)
        if blocking:
            handle.wait(timeout=timeout)
        return handle

    def _nav_follow_purepursuit_path(
        self,
        waypoints_mm: list[tuple[float, float]],
        max_vel_mm: float,
        lookahead_mm: float,
        advance_radius_mm: float,
        tolerance_mm: float,
        max_angular_rad_s: float = 1.0,
        update_hz: float = float(DEFAULT_NAV_HZ),
    ) -> None:
        """Navigation thread body: pure-pursuit to an ordered list of waypoints (mm)."""
        from robot.algorithms.path_planner import PurePursuitPlanner

        planner = PurePursuitPlanner(
            lookahead_dist=lookahead_mm,
            max_angular=max_angular_rad_s,
            goal_tolerance=tolerance_mm,
        )
        self._nav_follow_path(
            waypoints_mm,
            planner,
            max_vel_mm,
            advance_radius_mm,
            tolerance_mm,
            update_hz=update_hz,
        )

    def _nav_follow_apf_path(
        self,
        waypoints_mm: list[tuple[float, float]],
        max_vel_mm: float,
        lookahead_mm: float,
        advance_radius_mm: float,
        tolerance_mm: float,
        repulsion_range_mm: float,
        max_angular_rad_s: float,
        repulsion_gain: float,
        robot_front_mm: float,
        robot_rear_mm: float,
        robot_half_width_mm: float,
        update_hz: float = float(DEFAULT_NAV_HZ),
    ) -> None:
        """Navigation thread body: APF path following via sequential single-goal APF.

        ``APFPlanner`` itself is a single-goal planner. This wrapper advances
        through the remaining waypoint list and asks APF for the velocity
        command toward the current goal waypoint while avoiding the live lidar
        obstacle cloud.
        """
        from robot.algorithms.path_planner import APFPlanner

        planner = APFPlanner(
            max_linear=max_vel_mm,
            max_angular=max_angular_rad_s,
            repulsion_gain=repulsion_gain,
            repulsion_range=repulsion_range_mm,
            goal_tolerance=tolerance_mm,
            robot_front_mm=robot_front_mm,
            robot_rear_mm=robot_rear_mm,
            robot_half_width_mm=robot_half_width_mm,
        )
        remaining_path = list(waypoints_mm)
        dt = 1.0 / update_hz

        # Fetch radius: rep_range clearance off the farthest rectangle corner.
        fetch_radius_mm = (
            repulsion_range_mm
            + robot_front_mm
            + robot_half_width_mm
            + float(self.APF_TRACK_INPUT_MARGIN_MM)
        )

        while not self._nav_cancel.is_set():
            x_mm, y_mm, theta_rad = self._robot.odometry._get_pose_mm()
            remaining_path = self._advance_remaining_path(
                remaining_path, x_mm, y_mm, advance_radius_mm
            )

            goal_x_mm, goal_y_mm = remaining_path[0]
            if (
                len(remaining_path) == 1
                and _dist2d(x_mm, y_mm, goal_x_mm, goal_y_mm) <= tolerance_mm
            ):
                self._robot.drive._stop()
                return

            obstacle_disks = self._robot.lidar._get_nearest_tracked_obstacle_disks_world_mm(
                (x_mm, y_mm, theta_rad),
                fetch_radius_mm,
                int(self.APF_MAX_PLANNER_TRACKS),
            )

            linear_mm, angular_rad_s = planner.navigate_to_goal(
                (x_mm, y_mm, theta_rad),
                (goal_x_mm, goal_y_mm),
                obstacle_disks,
            )
            self._robot.drive._send_body_velocity_mm(linear_mm, angular_rad_s)
            if not self._sleep_with_cancel(dt):
                break

        self._robot.drive._stop()

    def _nav_lapf_to_goal(
        self,
        goal_mm: tuple[float, float],
        max_vel_mm: float,
        tolerance_mm: float,
        leash_length_mm: float,
        repulsion_range_mm: float,
        target_speed_mm_s: float,
        max_angular_rad_s: float,
        repulsion_gain: float,
        attraction_gain: float,
        force_ema_alpha: float,
        inflation_margin_mm: float,
        leash_half_angle_deg: float,
        update_hz: float = float(DEFAULT_NAV_HZ),
    ) -> None:
        from robot.algorithms.path_planner import LeashedAPFPlanner

        tracker_lookahead_mm = max(100.0, min(leash_length_mm, 250.0))
        planner = LeashedAPFPlanner(
            max_linear=max_vel_mm,
            max_angular=max_angular_rad_s,
            target_speed=target_speed_mm_s,
            repulsion_gain=repulsion_gain,
            repulsion_range=repulsion_range_mm,
            goal_tolerance=tolerance_mm,
            attraction_gain=attraction_gain,
            force_ema_alpha=force_ema_alpha,
            leash_length_mm=leash_length_mm,
            leash_half_angle_deg=leash_half_angle_deg,
            inflation_margin_mm=inflation_margin_mm,
            tracker_lookahead_mm=tracker_lookahead_mm,
        )
        dt = 1.0 / update_hz
        fetch_radius_mm = (
            repulsion_range_mm
            + leash_length_mm
            + inflation_margin_mm
            + float(self.APF_TRACK_INPUT_MARGIN_MM)
        )

        while not self._nav_cancel.is_set():
            pose_mm = self._robot.odometry._get_pose_mm()
            x_mm, y_mm, _theta_rad = pose_mm
            goal_x_mm, goal_y_mm = goal_mm

            if _dist2d(x_mm, y_mm, goal_x_mm, goal_y_mm) <= tolerance_mm:
                self._robot.drive._stop()
                self._set_virtual_target_world_mm(None)
                return

            obstacle_disks = self._robot.lidar._get_nearest_tracked_obstacle_disks_world_mm(
                pose_mm,
                fetch_radius_mm,
                int(self.LAPF_MAX_PLANNER_TRACKS),
            )

            linear_mm, angular_rad_s = planner.navigate_to_goal(
                pose_mm,
                goal_mm,
                obstacle_disks,
                dt,
            )
            self._set_virtual_target_world_mm(planner.get_virtual_target())
            self._robot.drive._send_body_velocity_mm(linear_mm, angular_rad_s)
            if not self._sleep_with_cancel(dt):
                break

        self._robot.drive._stop()
        self._set_virtual_target_world_mm(None)

    def _nav_follow_path(
        self,
        waypoints_mm: list[tuple[float, float]],
        planner,
        max_vel_mm: float,
        advance_radius_mm: float,
        tolerance_mm: float,
        update_hz: float = float(DEFAULT_NAV_HZ),
    ) -> None:
        """Shared path-following loop for pure pursuit and APF planners."""
        remaining_path = list(waypoints_mm)
        dt = 1.0 / update_hz

        while not self._nav_cancel.is_set():
            x_mm, y_mm, theta_rad = self._robot.odometry._get_pose_mm()
            remaining_path = self._advance_remaining_path(
                remaining_path, x_mm, y_mm, advance_radius_mm
            )

            goal_x_mm, goal_y_mm = remaining_path[0]
            if (
                len(remaining_path) == 1
                and _dist2d(x_mm, y_mm, goal_x_mm, goal_y_mm) <= tolerance_mm
            ):
                self._robot.drive._stop()
                return

            linear_mm, angular_rad_s = planner.compute_velocity(
                (x_mm, y_mm, theta_rad), remaining_path, max_vel_mm
            )
            self._robot.drive._send_body_velocity_mm(linear_mm, angular_rad_s)
            if not self._sleep_with_cancel(dt):
                break

        self._robot.drive._stop()

    @staticmethod
    def _advance_remaining_path(
        remaining_path: list[tuple[float, float]],
        x_mm: float,
        y_mm: float,
        advance_radius_mm: float,
    ) -> list[tuple[float, float]]:
        """Drop intermediate waypoints once within advance_radius; never drop the last."""
        while len(remaining_path) > 1:
            next_x_mm, next_y_mm = remaining_path[0]
            if _dist2d(x_mm, y_mm, next_x_mm, next_y_mm) > advance_radius_mm:
                break
            remaining_path.pop(0)
        return remaining_path

    def _sleep_with_cancel(self, seconds: float) -> bool:
        """Wait for up to seconds, waking early if motion is cancelled.
        Returns True on full interval, False on cancel."""
        return not self._nav_cancel.wait(timeout=seconds)

    def _set_virtual_target_world_mm(self, target_mm: tuple[float, float] | None) -> None:
        with self._lock:
            self._virtual_target_mm = (
                None
                if target_mm is None
                else (
                    float(target_mm[0]),
                    float(target_mm[1]),
                )
            )

        msg = VirtualTarget()
        msg.header.stamp = self._ros.node.get_clock().now().to_msg()
        if target_mm is None:
            msg.active = False
            msg.x = 0.0
            msg.y = 0.0
        else:
            msg.active = True
            msg.x = float(target_mm[0])
            msg.y = float(target_mm[1])
        self._ros.virtual_target.publish(msg)
