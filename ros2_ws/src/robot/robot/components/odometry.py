from __future__ import annotations

import math
import threading
import time

from bridge_interfaces.msg import (
    FusedPose,
    SensorKinematics,
    SysOdomParamReq,
    SysOdomParamRsp,
    SysOdomParamSet,
    SysOdomReset,
)

from robot.algorithms.sensor_fusion import (
    OrientationComplementaryFilter,
    PositionComplementaryFilter,
    SensorFusion,
)
from robot.internal.constants import INITIAL_THETA_DEG

from . import Component
from .navigation import _wrap_angle


class Odometry(Component):
    def __init__(self, robot):
        super().__init__(robot)
        self._odom_confirm_event = threading.Event()
        self._odom_reset_pending: bool = False
        self._fused_theta: float = math.radians(INITIAL_THETA_DEG)
        self._orientation_fusion: OrientationComplementaryFilter = OrientationComplementaryFilter(
            alpha=0.0
        )
        self._pose: tuple = (0.0, 0.0, 0.0)  # x_mm, y_mm, theta_rad (raw odometry)
        self._fused_x_mm: float = 0.0
        self._fused_y_mm: float = 0.0
        self._fused_pose_available: bool = False
        self._pos_fusion: PositionComplementaryFilter = PositionComplementaryFilter(alpha=0.10)
        self._vel: tuple = (0.0, 0.0, 0.0)  # vx_mm_s, vy_mm_s, vtheta_rad_s
        self._odom_traj: list[tuple[float, float]] = []
        self._fused_traj: list[tuple[float, float]] = []
        self._pose_event: threading.Event = threading.Event()
        self._odom_reset_event: threading.Event = threading.Event()
        self._pose_time = 0.0

    def pose(self) -> tuple[float, float, float]:
        self._require_pose()
        return self._get_odometry_pose()

    def reset(self) -> None:
        self._robot.system._require_running()
        self._request_reset()
        if not self._wait_for_odometry_reset():
            raise TimeoutError("Odometry reset was not confirmed.")

    def _require_pose(self):
        if not self._pose_time or time.monotonic() - self._pose_time > 0.5:
            raise RuntimeError("No recent /sensor_kinematics.")

    def _parameters(self):
        drive = self._robot.config.drive
        return {
            "wheel_diameter_mm": drive.wheel_diameter_mm,
            "wheel_base_mm": drive.wheel_spacing_mm,
            "initial_theta_deg": INITIAL_THETA_DEG,
            "left_motor_number": drive.left.motor,
            "left_motor_dir_inverted": drive.left.inverted,
            "right_motor_number": drive.right.motor,
            "right_motor_dir_inverted": drive.right.inverted,
        }

    def _configure(self, timeout: float) -> bool:
        msg = SysOdomParamSet()
        for key, value in self._parameters().items():
            setattr(msg, key, value)
        self._odom_confirm_event.clear()
        self._ros.odom_param.publish(msg)
        deadline = time.monotonic() + timeout
        while (remaining := deadline - time.monotonic()) > 0:
            if self._odom_confirm_event.wait(min(0.1, remaining)):
                return True
            self._request_parameters()
        return self._odom_confirm_event.is_set()

    def _on_odom_param_rsp(self, msg: SysOdomParamRsp) -> None:
        if all(
            math.isclose(getattr(msg, key), value, abs_tol=1e-3)
            for key, value in self._parameters().items()
        ):
            self._odom_confirm_event.set()
        else:
            self._odom_confirm_event.clear()

    def _on_kinematics(self, msg: SensorKinematics) -> None:
        with self._lock:
            self._pose_time = time.monotonic()
            self._pose = (msg.x, msg.y, msg.theta)
            self._vel = (msg.vx, msg.vy, msg.v_theta)

            relative_ahrs = self._robot.imu._ahrs_heading
            if self._odom_reset_pending:
                relative_ahrs = None
                heading_error = _wrap_angle(msg.theta - math.radians(INITIAL_THETA_DEG))
                if abs(heading_error) < math.radians(5) and math.hypot(msg.x, msg.y) < 5:
                    self._odom_reset_pending = False
                    self._odom_reset_event.set()

            linear_vel = math.hypot(float(msg.vx), float(msg.vy))
            angular_vel = float(msg.v_theta)
            gps_fresh = (
                self._robot.gps._gps_last_time > 0.0
                and (time.monotonic() - self._robot.gps._gps_last_time)
                < self._robot.gps._gps_timeout_s
            )
            self._fused_theta = self._orientation_fusion.update(
                odom_theta=msg.theta,
                mag_heading=relative_ahrs,
                linear_vel=linear_vel,
                angular_vel=angular_vel,
                fused_x=self._fused_x_mm if gps_fresh else None,
                fused_y=self._fused_y_mm if gps_fresh else None,
            )
            gps_x = self._robot.gps._gps_x_mm if gps_fresh else None
            gps_y = self._robot.gps._gps_y_mm if gps_fresh else None
            self._fused_x_mm, self._fused_y_mm = self._pos_fusion.update(msg.x, msg.y, gps_x, gps_y)
            if gps_fresh:
                self._fused_pose_available = True
            _raw_odom = (float(msg.x), float(msg.y))
            _raw_fused = (self._fused_x_mm, self._fused_y_mm)

        self._pose_event.set()
        self._pose_event.clear()
        if not self._robot.system._started:
            return

        self._odom_traj.append(_raw_odom)
        self._fused_traj.append(_raw_fused)

        _fp = FusedPose()
        _fp.header.stamp = self._ros.node.get_clock().now().to_msg()
        _fp.x = float(_raw_fused[0])
        _fp.y = float(_raw_fused[1])
        _fp.theta = float(self._fused_theta)
        _fp.gps_active = bool(gps_fresh)
        self._ros.fused_pose.publish(_fp)

    def _request_reset(self) -> None:
        """Wait for a kinematics sample near the configured reset pose."""
        with self._lock:
            self._odom_reset_pending = True
            self._odom_reset_event.clear()
            self._fused_pose_available = False
            self._robot.gps._gps_last_time = 0.0
            self._pos_fusion.reset()
            if hasattr(self._orientation_fusion, "reset"):
                self._orientation_fusion.reset()
        msg = SysOdomReset()
        msg.flags = 0
        self._ros.odom.publish(msg)

    def _request_parameters(self) -> None:
        """Request the current firmware odometry parameter snapshot."""
        msg = SysOdomParamReq()
        msg.target = 0xFF
        self._ros.odom_param_req.publish(msg)

    def _get_odometry_pose(self) -> tuple[float, float, float]:
        """
        Return raw odometry as (x, y, theta_deg) in the current unit and degrees.

        This is always the direct `/sensor_kinematics` pose in the local
        odometry-reset frame, without GPS position fusion.
        """
        x_mm, y_mm, theta_rad = self._get_odometry_pose_mm()
        s = self._robot._unit.value
        return x_mm / s, y_mm / s, math.degrees(theta_rad)

    def _has_fused_pose(self) -> bool:
        """
        Return True once GPS has been incorporated into the position filter.

        The fused pose can remain available even while `robot.gps.active()` is
        false, because the filter dead-reckons from the last fused anchor while
        GPS is temporarily stale.
        """
        with self._lock:
            return bool(self._fused_pose_available)

    def _get_pose(self) -> tuple[float, float, float]:
        """
        Return the current navigation pose as (x, y, theta_deg).

        Before GPS has been incorporated, this is raw odometry. After the first
        accepted GPS fix has been incorporated, this becomes the GPS/odometry
        fused position. `theta_deg` is always the current navigation heading.
        """
        x_mm, y_mm, theta_rad = self._get_pose_mm()
        s = self._robot._unit.value
        return x_mm / s, y_mm / s, math.degrees(theta_rad)

    def get_velocity(self) -> tuple[float, float, float]:
        """Return (vx, vy, v_theta_deg_s) in user units/s and degrees/s."""
        with self._lock:
            vx, vy, vt = self._vel
        s = self._robot._unit.value
        return vx / s, vy / s, math.degrees(vt)

    def wait_for_pose_update(self, timeout: float = None) -> bool:
        """Block until the next /sensor_kinematics message arrives (~25 Hz)."""
        return self._pose_event.wait(timeout=timeout)

    def _wait_for_odometry_reset(self, timeout: float = 2.0) -> bool:
        """Block until the firmware confirms the odometry reset (within 5 mm of the origin and 5° of the initial heading).

        Returns True if the reset was confirmed within timeout, False on timeout.
        """
        return self._odom_reset_event.wait(timeout=timeout)

    def _get_fused_pose(self) -> tuple[float, float, float] | None:
        """
        Return the fused navigation pose, or None if GPS has not been incorporated yet.
        """
        if not self._has_fused_pose():
            return None
        with self._lock:
            x_mm = self._fused_x_mm
            y_mm = self._fused_y_mm
            theta_rad = self._fused_theta
        s = self._robot._unit.value
        return x_mm / s, y_mm / s, math.degrees(theta_rad)

    def save_trajectory_image(self, path: str = "trajectory.png") -> None:
        """Save a PNG comparing raw odometry vs fused trajectory. Requires matplotlib."""
        try:
            import matplotlib.pyplot as plt
        except ImportError:
            self._ros.node.get_logger().error(
                "matplotlib not installed; cannot save trajectory image"
            )
            return

        odom = list(self._odom_traj)
        fused = list(self._fused_traj)
        if not odom:
            self._ros.node.get_logger().warn("No trajectory data to save")
            return

        fig, ax = plt.subplots(figsize=(8, 8))
        ox, oy = zip(*odom)
        ax.plot(ox, oy, label="odometry (raw)", color="steelblue", linewidth=1.5)
        if fused:
            fx, fy = zip(*fused)
            ax.plot(
                fx, fy, label="fused (GPS+odom)", color="darkorange", linewidth=1.5, linestyle="--"
            )
        ax.scatter([ox[0]], [oy[0]], color="green", zorder=5, label="start")
        ax.scatter([ox[-1]], [oy[-1]], color="red", zorder=5, label="end")
        ax.set_xlabel("x (mm)")
        ax.set_ylabel("y (mm)")
        ax.set_title("Trajectory: raw odometry vs fused")
        ax.legend()
        ax.set_aspect("equal")
        fig.tight_layout()
        fig.savefig(path, dpi=150)
        plt.close(fig)
        self._ros.node.get_logger().info(f"Trajectory image saved to {path}")

    def _get_pose_mm(self) -> tuple[float, float, float]:
        """Return the current navigation pose (raw odom or fused) without unit conversion."""
        with self._lock:
            if self._fused_pose_available:
                return self._fused_x_mm, self._fused_y_mm, self._fused_theta
            return self._pose

    def _get_odometry_pose_mm(self) -> tuple[float, float, float]:
        """Return raw odometry (x_mm, y_mm, theta_rad) without unit conversion."""
        with self._lock:
            return (
                float(self._pose[0]),
                float(self._pose[1]),
                float(self._pose[2]),
            )

    def set_orientation_fusion_strategy(self, strategy: SensorFusion) -> None:
        """
        Replace the active heading-fusion strategy.
        Any SensorFusion subclass is accepted.
        The new strategy takes effect on the next kinematics update.
        """
        if strategy.measurement_type != "orientation":
            raise ValueError(
                f"Orientation fusion strategy must have measurement_type='orientation', "
                f"but got '{strategy.measurement_type}'"
            )
        with self._lock:
            self._orientation_fusion = strategy

    def set_orientation_fusion_alpha(self, alpha: float) -> None:
        """
        Set the AHRS heading weight for the complementary filter (0.0–1.0).

        Only valid when the active strategy is OrientationComplementaryFilter.
        Raises TypeError if a different strategy is active.
        Lower values trust odometry more; higher values correct drift faster.
        """
        with self._lock:
            if not isinstance(self._orientation_fusion, OrientationComplementaryFilter):
                raise TypeError(
                    f"set_orientation_fusion_alpha() requires OrientationComplementaryFilter, "
                    f"but active strategy is {type(self._orientation_fusion).__name__}. "
                    "Use set_orientation_fusion_strategy(OrientationComplementaryFilter(alpha)) instead."
                )
            self._orientation_fusion.alpha = max(0.0, min(1.0, float(alpha)))

    def set_position_fusion_strategy(self, strategy: SensorFusion) -> None:
        """Replace the active position-fusion strategy."""
        if strategy.measurement_type != "position":
            raise ValueError(
                f"Position fusion strategy must have measurement_type='position', "
                f"but got '{strategy.measurement_type}'"
            )
        with self._lock:
            self._pos_fusion = strategy

    def set_position_fusion_alpha(self, alpha: float) -> None:
        """
        Set the GPS weight for position fusion (0.0–1.0).
        0.0 = trust odometry only; 1.0 = snap to GPS each tick.
        Default is 0.10.
        """
        with self._lock:
            self._pos_fusion.alpha = max(0.0, min(1.0, float(alpha)))
