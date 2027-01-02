from __future__ import annotations

import math
import time
from collections.abc import Callable

import numpy as np
from bridge_interfaces.msg import (
    LidarWorldPoints,
    SensorImu,
    TagDetectionArray,
    TrackedObstacle,
    TrackedObstacleArray,
)
from sensor_msgs.msg import LaserScan

from robot.algorithms.obstacle_tracking import ObstacleTracker
from robot.internal.hardware import require_finite_float

from . import Component


class IMU(Component):
    def __init__(self, robot):
        super().__init__(robot)
        self._imu: SensorImu | None = None
        self._ahrs_heading: float | None = None
        self._imu_time = 0.0

    def active(self) -> bool:
        """A calibrated heading has arrived within the last second."""
        with self._lock:
            return self._fresh_heading() is not None

    def heading_deg(self) -> float:
        """Return calibrated AHRS yaw in degrees, independent of wheel odometry."""
        with self._lock:
            heading = self._fresh_heading()
        if heading is None:
            raise RuntimeError("No recent calibrated IMU heading. Check /sensor_imu.")
        return math.degrees(heading)

    def _fresh_heading(self) -> float | None:
        if time.monotonic() - self._imu_time >= 1.0:
            return None
        return self._ahrs_heading

    def _on_imu(self, msg: SensorImu) -> None:
        heading = None
        if msg.mag_calibrated:
            w, x, y, z = msg.quat_w, msg.quat_x, msg.quat_y, msg.quat_z
            norm_squared = w * w + x * x + y * y + z * z
            if math.isfinite(norm_squared) and norm_squared > 0:
                heading = math.atan2(
                    2 * (w * z + x * y), norm_squared - 2 * (y * y + z * z)
                )
        with self._lock:
            self._imu = msg
            self._ahrs_heading = heading
            self._imu_time = time.monotonic()

    def _get_imu(self) -> SensorImu | None:
        with self._lock:
            return self._imu


class GPS(Component):
    def __init__(self, robot):
        super().__init__(robot)
        self._gps_x_mm: float = 0.0
        self._gps_y_mm: float = 0.0
        self._gps_last_time: float = 0.0
        self._gps_timeout_s: float = 1.0

    def active(self) -> bool:
        with self._lock:
            return self._has_fix()

    def position(self) -> tuple[float, float]:
        """Return the latest tag fix in world mm, corrected for the sensor mount."""
        with self._lock:
            if not self._has_fix():
                raise RuntimeError("No recent GPS fix for the configured tag.")
            return self._gps_x_mm, self._gps_y_mm

    def _has_fix(self) -> bool:
        return (
            self._gps_last_time > 0
            and time.monotonic() - self._gps_last_time < self._gps_timeout_s
        )

    def _on_tag_detections(self, msg: TagDetectionArray) -> None:
        mount = self._robot.config.sensors.gps
        for det in msg.detections:
            if det.tag_id != mount.tag_id or not (math.isfinite(det.x) and math.isfinite(det.y)):
                continue
            with self._lock:
                theta = self._robot.odometry._fused_theta
                c, s = math.cos(theta), math.sin(theta)
                self._gps_x_mm = float(det.x) * 1000 - (mount.x_mm * c - mount.y_mm * s)
                self._gps_y_mm = float(det.y) * 1000 - (mount.x_mm * s + mount.y_mm * c)
                self._gps_last_time = time.monotonic()
            break


class Lidar(Component):
    OBSTACLE_TRACK_INPUT_RANGE_MM: float = 1200.0
    OBSTACLE_TRACK_MAX_INPUT_POINTS: int = 250
    OBSTACLE_TRACK_CLUSTER_NEIGHBOR_MM: float = 90.0
    OBSTACLE_TRACK_CLUSTER_MIN_POINTS: int = 3
    OBSTACLE_TRACK_MAX_DISK_RADIUS_MM: float = 75.0
    OBSTACLE_TRACK_RADIUS_MARGIN_MM: float = 20.0
    OBSTACLE_TRACK_ASSOCIATION_DIST_MM: float = 180.0
    OBSTACLE_TRACK_TTL_S: float = 1.5
    OBSTACLE_TRACK_MIN_HITS_TO_CONFIRM: int = 2
    OBSTACLE_TRACK_MAX_TRACKS: int = 12

    def __init__(self, robot):
        super().__init__(robot)
        self._obstacle_tracker = ObstacleTracker(
            cluster_neighbor_mm=self.OBSTACLE_TRACK_CLUSTER_NEIGHBOR_MM,
            cluster_min_points=self.OBSTACLE_TRACK_CLUSTER_MIN_POINTS,
            max_disk_radius_mm=self.OBSTACLE_TRACK_MAX_DISK_RADIUS_MM,
            disk_radius_margin_mm=self.OBSTACLE_TRACK_RADIUS_MARGIN_MM,
            association_dist_mm=self.OBSTACLE_TRACK_ASSOCIATION_DIST_MM,
            ttl_s=self.OBSTACLE_TRACK_TTL_S,
            min_hits_to_confirm=self.OBSTACLE_TRACK_MIN_HITS_TO_CONFIRM,
            max_tracks=self.OBSTACLE_TRACK_MAX_TRACKS,
        )
        self._obstacle_tracks = []
        self._obstacles_mm: np.ndarray = np.float64([])
        self._obstacle_provider: Callable[[], list[tuple[float, float]]] | None = None
        self._scan_time = 0.0

    def active(self) -> bool:
        return self._scan_time > 0 and time.monotonic() - self._scan_time < 1.0

    def points(self) -> list[tuple[float, float]]:
        self._require_scan()
        return self._get_obstacles()

    def obstacle_tracks(
        self, include_unconfirmed: bool = False
    ) -> list[dict[str, float | int]]:
        """Return tracked obstacle disks in world frame."""
        self._require_scan()
        tracks = self._obstacle_tracker.get_tracks(
            time.monotonic(),
            include_unconfirmed=include_unconfirmed,
        )
        return [
            {
                "id": int(track.track_id),
                "x": float(track.x_mm),
                "y": float(track.y_mm),
                "radius": float(track.radius_mm),
                "hits": int(track.hit_count),
            }
            for track in tracks
        ]

    def _require_scan(self) -> None:
        if not self.active():
            raise RuntimeError("No recent /scan. Check LiDAR and the robot profile.")

    def _set_obstacles(self, obstacles: list[tuple[float, float]]) -> None:
        converted = np.float64(
            [
                (
                    require_finite_float("obstacle_x", obs_x) * self._robot._unit.value,
                    require_finite_float("obstacle_y", obs_y) * self._robot._unit.value,
                )
                for obs_x, obs_y in obstacles
            ]
        )
        with self._lock:
            self._obstacles_mm = converted

    def _get_obstacles(self) -> list[tuple[float, float]]:
        scale = self._robot._unit.value
        return [(x_mm / scale, y_mm / scale) for x_mm, y_mm in self._get_obstacles_mm()]

    def _set_obstacle_provider(
        self,
        provider: Callable[[], list[tuple[float, float]]] | None,
    ) -> None:
        if provider is not None and not callable(provider):
            raise TypeError("provider must be callable or None")
        with self._lock:
            self._obstacle_provider = provider

    def _get_obstacles_mm(self) -> list[tuple[float, float]]:
        with self._lock:
            cached = list(self._obstacles_mm)
            provider = self._obstacle_provider

        dynamic: list[tuple[float, float]] = []
        if provider is not None:
            try:
                provided = provider() or []
                dynamic = [
                    (
                        require_finite_float("obstacle_x_mm", obs_x),
                        require_finite_float("obstacle_y_mm", obs_y),
                    )
                    for obs_x, obs_y in provided
                ]
            except Exception as exc:
                self._ros.node.get_logger().error(f"obstacle provider failed: {exc}")

        return cached + dynamic

    def _get_nearest_tracked_obstacle_disks_world_mm(
        self,
        pose_mm: tuple[float, float, float],
        max_distance_mm: float,
        max_count: int,
    ) -> np.ndarray:
        x_mm, y_mm, _theta_rad = pose_mm
        tracks = self.obstacle_tracks(include_unconfirmed=False)
        if not tracks:
            return np.empty((0, 3), dtype=float)

        ranked: list[tuple[float, dict[str, float | int]]] = []
        for track in tracks:
            cx = float(track["x"])
            cy = float(track["y"])
            radius = float(track["radius"])
            boundary_distance = max(0.0, math.hypot(cx - x_mm, cy - y_mm) - radius)
            if boundary_distance <= max_distance_mm:
                ranked.append((boundary_distance, track))

        ranked.sort(key=lambda item: item[0])
        selected = ranked[: max(0, int(max_count))]
        if not selected:
            return np.empty((0, 3), dtype=float)

        return np.asarray(
            [
                [float(track["x"]), float(track["y"]), float(track["radius"])]
                for _distance, track in selected
            ],
            dtype=float,
        )

    def _on_lidar(self, msg: LaserScan) -> None:
        mount = self._robot.config.sensors.lidar
        ranges = np.asarray(msg.ranges, dtype=float)
        valid = np.isfinite(ranges) & (ranges > msg.range_min) & (ranges < msg.range_max)
        ranges = ranges * 1000
        valid &= (ranges >= mount.min_range_mm) & (ranges <= mount.max_range_mm)
        angles = (
            msg.angle_min
            + np.flatnonzero(valid) * msg.angle_increment
            + math.radians(mount.yaw_deg)
        )
        points = np.column_stack(
            (
                ranges[valid] * np.cos(angles) + mount.x_mm,
                ranges[valid] * np.sin(angles) + mount.y_mm,
            )
        )
        with self._lock:
            self._scan_time = time.monotonic()
            self._obstacles_mm = points

        pose = self._robot.odometry._get_pose_mm()
        world_points = self._obstacles_robot_to_world_mm(points, pose)
        self._publish_lidar_world(world_points, pose)
        if self._robot.system._started:
            self._update_obstacle_tracks(points, world_points)

    def _obstacles_robot_to_world_mm(
        self,
        obstacles_mm,
        pose_mm: tuple[float, float, float],
    ) -> np.ndarray:
        obstacles = np.asarray(obstacles_mm, dtype=float)
        if obstacles.ndim != 2 or obstacles.shape[0] == 0:
            return np.empty((0, 2), dtype=float)

        x_mm, y_mm, theta_rad = pose_mm
        cos_t = math.cos(theta_rad)
        sin_t = math.sin(theta_rad)
        wx = x_mm + obstacles[:, 0] * cos_t - obstacles[:, 1] * sin_t
        wy = y_mm + obstacles[:, 0] * sin_t + obstacles[:, 1] * cos_t
        return np.column_stack((wx, wy))

    def _update_obstacle_tracks(self, robot_points: np.ndarray, world_points: np.ndarray) -> None:
        distances = np.linalg.norm(robot_points, axis=1)
        nearby = np.flatnonzero(distances <= self.OBSTACLE_TRACK_INPUT_RANGE_MM)
        if nearby.size > self.OBSTACLE_TRACK_MAX_INPUT_POINTS:
            nearest = np.argsort(distances[nearby])[: self.OBSTACLE_TRACK_MAX_INPUT_POINTS]
            nearby = nearby[nearest]

        tracks = self._obstacle_tracker.update(world_points[nearby], time.monotonic())
        with self._lock:
            self._obstacle_tracks = list(tracks)
        self._publish_obstacle_tracks()

    def _publish_obstacle_tracks(self) -> None:
        tracks = self.obstacle_tracks(include_unconfirmed=False)
        msg = TrackedObstacleArray()
        msg.header.stamp = self._ros.node.get_clock().now().to_msg()
        for track in tracks:
            item = TrackedObstacle()
            item.id = int(track["id"])
            item.x = float(track["x"])
            item.y = float(track["y"])
            item.radius = float(track["radius"])
            msg.obstacles.append(item)
        self._ros.obstacle_tracks.publish(msg)

    def _publish_lidar_world(
        self, world_points: np.ndarray, pose: tuple[float, float, float]
    ) -> None:
        msg = LidarWorldPoints()
        msg.header.stamp = self._ros.node.get_clock().now().to_msg()
        msg.xs = world_points[:, 0].tolist()
        msg.ys = world_points[:, 1].tolist()
        msg.robot_x, msg.robot_y, msg.robot_theta = map(float, pose)
        self._ros.lidar_world.publish(msg)
