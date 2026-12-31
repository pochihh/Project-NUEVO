"""Internal lane-switch navigation used by programs/legacy/lane_navigation.py."""
from __future__ import annotations

import math


class LegacyMixin:

    @property
    def planner(self):
        """Legacy alias for the current obstacle-avoidance planner instance."""
        return self._obstacle_avoidance_planner

    def _set_obstacle_avoidance_path(self, path: list[tuple[float, float]]) -> None:
        if self._obstacle_avoidance_planner is None:
            raise RuntimeError(
                "Obstacle-avoidance planner is not initialized. "
                "Call _nav_follow_pp_path(...) before setting its path."
            )
        self._obstacle_avoidance_planner.set_path(path)

    def _nav_follow_pp_path(
        self,
        lookahead_distance: float,
        max_linear_speed: float,
        max_angular_speed: float,
        goal_tolerance: float,
        obstacles_range: float,
        view_angle: float,
        safe_dist: float,
        avoidance_delay: int,
        offset: float,
        alpha_Ld: float,
        x_L: float = 0.0,
        lane_width: float = 600.0,
        obstacle_avoidance: bool = True,
    ) -> None:
        from robot.path_planner import PurePursuitPlannerWithAvoidance
        self._obstacle_avoidance_planner = PurePursuitPlannerWithAvoidance(
            lookahead_distance=lookahead_distance,
            max_linear_speed=max_linear_speed,
            max_angular_speed=max_angular_speed,
            goal_tolerance=goal_tolerance,
            obstacles_range=obstacles_range,
            view_angle=view_angle,
            safe_dist=safe_dist,
            avoidance_delay=avoidance_delay,
            offset=offset,
            x_L=x_L,
            lane_width=lane_width,
            alpha_Ld=alpha_Ld,
            obstacle_avoidance=obstacle_avoidance,
        )

    def _nav_follow_pp_path_loop(self):
        with self._lock:
            obstacles = self._obstacles_mm.copy()
            pose = self._pose

        if self._obstacle_avoidance_planner is None:
            raise RuntimeError(
                "Obstacle-avoidance planner is not initialized. "
                "Call _nav_follow_pp_path(...) before entering the loop."
            )

        v, w = self._obstacle_avoidance_planner.compute_velocity(pose, obstacles)
        self.set_velocity(v, math.degrees(w))

        if self._obstacle_avoidance_planner.TargetReached(
            self._obstacle_avoidance_planner.remaining_path,
            pose[0],
            pose[1],
        ):
            print("MOVING: Target reached! Stopping.")
            print(self._obstacle_avoidance_planner.remaining_path, pose[0], pose[1])
            self.stop()
            return "IDLE"

        return "MOVING"
