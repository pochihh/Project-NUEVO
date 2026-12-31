"""Ray-cast circular obstacles in the world frame and publish a simulated scan."""

from __future__ import annotations

import math
import os

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan

from bridge_interfaces.msg import SensorKinematics

# Each world-frame obstacle is (x_mm, y_mm, radius_mm).
OBSTACLES: list[tuple[float, float, float]] = [
    (600.0,  400.0, 120.0),
    (1100.0, 700.0, 150.0),
    (300.0,  900.0,  80.0),
]

_ANGLE_MIN       = -math.pi
_ANGLE_MAX       =  math.pi
_NUM_POINTS      = 360
_SCAN_RATE_HZ    = 10.0


class MockLidarNode(Node):
    def __init__(self) -> None:
        super().__init__('mock_lidar')
        self._x = self.declare_parameter('x_mm', rclpy.Parameter.Type.DOUBLE).value
        self._y = self.declare_parameter('y_mm', rclpy.Parameter.Type.DOUBLE).value
        self._yaw = math.radians(self.declare_parameter('yaw_deg', rclpy.Parameter.Type.DOUBLE).value)
        self._min_m = self.declare_parameter('min_range_mm', rclpy.Parameter.Type.DOUBLE).value / 1000
        self._max_m = self.declare_parameter('max_range_mm', rclpy.Parameter.Type.DOUBLE).value / 1000

        best_effort = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=1,
        )

        self._pub = self.create_publisher(LaserScan, '/scan', 10)
        self._sub = self.create_subscription(
            SensorKinematics,
            '/sensor_kinematics',
            self._on_kinematics,
            best_effort,
        )
        self._timer = self.create_timer(1.0 / _SCAN_RATE_HZ, self._publish_scan)

        self._rx_mm: float = 0.0
        self._ry_mm: float = 0.0
        self._rtheta: float = 0.0

        self._angles = np.linspace(_ANGLE_MIN, _ANGLE_MAX, _NUM_POINTS, endpoint=False)

        self.get_logger().info(
            f'Mock lidar started — {len(OBSTACLES)} obstacle(s), '
            f'{_NUM_POINTS} pts @ {_SCAN_RATE_HZ:.0f} Hz'
        )

    def _on_kinematics(self, msg: SensorKinematics) -> None:
        self._rx_mm  = float(msg.x)
        self._ry_mm  = float(msg.y)
        self._rtheta = float(msg.theta)

    def _publish_scan(self) -> None:
        ranges = self._raycast()

        msg = LaserScan()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = 'laser'
        msg.angle_min       = float(_ANGLE_MIN)
        msg.angle_max       = float(_ANGLE_MAX)
        msg.angle_increment = float((_ANGLE_MAX - _ANGLE_MIN) / _NUM_POINTS)
        msg.time_increment  = 0.0
        msg.scan_time       = float(1.0 / _SCAN_RATE_HZ)
        msg.range_min       = float(self._min_m)
        msg.range_max       = float(self._max_m)
        msg.ranges          = ranges.tolist()
        msg.intensities     = []

        self._pub.publish(msg)

    def _raycast(self) -> np.ndarray:
        c, s = math.cos(self._rtheta), math.sin(self._rtheta)
        rx_m = (self._rx_mm + c * self._x - s * self._y) / 1000
        ry_m = (self._ry_mm + s * self._x + c * self._y) / 1000

        world_angles = self._rtheta + self._angles + self._yaw
        dirs_x = np.cos(world_angles)
        dirs_y = np.sin(world_angles)

        ranges = np.full(_NUM_POINTS, self._max_m, dtype=np.float64)

        for ox_mm, oy_mm, orad_mm in OBSTACLES:
            ox_m   = ox_mm   / 1000.0
            oy_m   = oy_mm   / 1000.0
            orad_m = orad_mm / 1000.0

            fx = rx_m - ox_m
            fy = ry_m - oy_m

            b    = 2.0 * (fx * dirs_x + fy * dirs_y)
            c    = fx*fx + fy*fy - orad_m*orad_m
            disc = b*b - 4.0*c

            hit  = disc >= 0
            t    = np.where(hit, (-b - np.sqrt(np.maximum(disc, 0.0))) * 0.5, np.inf)
            valid = hit & (t > self._min_m) & (t < ranges)
            ranges = np.where(valid, t, ranges)

        return ranges.astype(np.float32)


def main(args=None) -> None:
    if os.getenv('NUEVO_MOCK_LIDAR', '0') != '1':
        print('[mock_lidar] NUEVO_MOCK_LIDAR is not set — exiting.')
        return

    rclpy.init(args=args)
    node = MockLidarNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
