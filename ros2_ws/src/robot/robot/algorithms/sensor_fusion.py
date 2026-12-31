"""Heading filters use radians. Position filters use millimetres."""

from __future__ import annotations

import math


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class SensorFusion:
    def __init__(self):
        self.measurement_type = None

    def update(self, *args, **kwargs):
        raise NotImplementedError


class OrientationComplementaryFilter(SensorFusion):
    """Blend the shortest angular difference toward the AHRS heading. Zero weight uses odometry."""

    def __init__(self, alpha: float = 0.0) -> None:
        super().__init__()
        self.alpha = max(0.0, min(1.0, float(alpha)))
        self.measurement_type = "orientation"

    def update(
        self,
        odom_theta: float,
        mag_heading: float | None,
        linear_vel: float,
        angular_vel: float,
        fused_x: float | None = None,
        fused_y: float | None = None,
    ) -> float:
        if mag_heading is None:
            return odom_theta
        return odom_theta + self.alpha * _wrap(mag_heading - odom_theta)


class GpsTangentOrientationFusion(SensorFusion):
    """Estimate heading from the direction of travel between successive GPS fixes."""

    def __init__(
        self,
        alpha: float = 0.15,
        min_displacement_mm: float = 200.0,
    ) -> None:
        super().__init__()
        self.alpha = max(0.0, min(1.0, float(alpha)))
        self.min_displacement_mm = float(min_displacement_mm)
        self.measurement_type = "orientation"
        self._ref_x: float | None = None
        self._ref_y: float | None = None
        self._tangent: float | None = None

    def reset(self) -> None:
        self._ref_x = None
        self._ref_y = None
        self._tangent = None

    def update(
        self,
        odom_theta: float,
        mag_heading: float | None,
        linear_vel: float,
        angular_vel: float,
        fused_x: float | None = None,
        fused_y: float | None = None,
    ) -> float:
        if fused_x is not None and fused_y is not None:
            self._try_update_tangent(odom_theta, fused_x, fused_y)
        if self._tangent is None:
            return odom_theta
        return odom_theta + self.alpha * _wrap(self._tangent - odom_theta)

    def _try_update_tangent(
        self, odom_theta: float, fused_x: float, fused_y: float
    ) -> None:
        if self._ref_x is None:
            self._ref_x = fused_x
            self._ref_y = fused_y
            return

        dx = fused_x - self._ref_x
        dy = fused_y - self._ref_y
        if math.hypot(dx, dy) < self.min_displacement_mm:
            return

        # Reverse travel would flip the inferred heading by 180°.
        if dx * math.cos(odom_theta) + dy * math.sin(odom_theta) < 0.0:
            self._ref_x = fused_x
            self._ref_y = fused_y
            return

        self._tangent = math.atan2(dy, dx)
        self._ref_x = fused_x
        self._ref_y = fused_y


class PositionComplementaryFilter(SensorFusion):
    """Propagate position with wheel odometry between GPS fixes."""

    def __init__(self, alpha: float = 0.10) -> None:
        super().__init__()
        self.alpha = max(0.0, min(1.0, float(alpha)))
        self._anchor_x_mm      = 0.0
        self._anchor_y_mm      = 0.0
        self._odom_x_at_anchor = 0.0
        self._odom_y_at_anchor = 0.0
        self._anchor_valid     = False
        self.measurement_type = "position"

    def reset(self) -> None:
        self._anchor_valid = False

    def update(
        self,
        odom_x: float,
        odom_y: float,
        gps_x: float | None,
        gps_y: float | None,
    ) -> tuple[float, float]:
        if gps_x is not None and gps_y is not None:
            if self._anchor_valid:
                prev_x = self._anchor_x_mm + (odom_x - self._odom_x_at_anchor)
                prev_y = self._anchor_y_mm + (odom_y - self._odom_y_at_anchor)
            else:
                prev_x, prev_y = odom_x, odom_y
            fused_x = prev_x + self.alpha * (gps_x - prev_x)
            fused_y = prev_y + self.alpha * (gps_y - prev_y)
            self._anchor_x_mm      = fused_x
            self._anchor_y_mm      = fused_y
            self._odom_x_at_anchor = odom_x
            self._odom_y_at_anchor = odom_y
            self._anchor_valid     = True
            return fused_x, fused_y
        if self._anchor_valid:
            return (
                self._anchor_x_mm + (odom_x - self._odom_x_at_anchor),
                self._anchor_y_mm + (odom_y - self._odom_y_at_anchor),
            )
        return odom_x, odom_y
