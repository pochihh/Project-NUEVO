from __future__ import annotations

import math
import unittest

from robot_fakes import FakeNode, RobotTestCase, make_kinematics, make_tag

from robot.algorithms.path_planner import PurePursuitPlanner
from robot.algorithms.sensor_fusion import OrientationComplementaryFilter


def _make_imu(module, *, mag_calibrated: bool, mag_x: float, mag_y: float):
    msg = module.SensorImu()
    msg.mag_calibrated = mag_calibrated
    msg.mag_x = mag_x
    msg.mag_y = mag_y
    yaw = math.atan2(mag_y, mag_x)
    msg.quat_w = math.cos(yaw / 2.0)
    msg.quat_x = 0.0
    msg.quat_y = 0.0
    msg.quat_z = math.sin(yaw / 2.0)
    return msg


class OrientationSensorFusionTests(RobotTestCase):
    def test_initial_fused_orientation_is_initial_theta_degrees(self) -> None:
        self.assertAlmostEqual(math.degrees(self.robot.odometry._fused_theta), 90.0, places=6)

    def test_uncalibrated_ahrs_does_not_affect_fused_theta(self) -> None:
        self.robot.imu._on_imu(_make_imu(self.mod, mag_calibrated=False, mag_x=1.0, mag_y=0.0))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=math.radians(45.0)))

        self.assertAlmostEqual(self.robot.navigation.pose()[2], 45.0, places=6)

    def test_no_imu_message_fused_theta_equals_odometry(self) -> None:
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=math.radians(30.0)))

        self.assertAlmostEqual(self.robot.navigation.pose()[2], 30.0, places=6)

    def test_ahrs_heading_east_is_zero(self) -> None:
        self.robot.imu._on_imu(_make_imu(self.mod, mag_calibrated=True, mag_x=1.0, mag_y=0.0))
        self.robot.odometry.set_orientation_fusion_alpha(1.0)
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=0.0))

        self.assertAlmostEqual(self.robot.navigation.pose()[2], 0.0, places=6)

    def test_ahrs_heading_north_is_90_degrees(self) -> None:
        self.robot.imu._on_imu(_make_imu(self.mod, mag_calibrated=True, mag_x=0.0, mag_y=1.0))
        self.robot.odometry.set_orientation_fusion_alpha(1.0)
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=0.0))

        self.assertAlmostEqual(self.robot.navigation.pose()[2], 90.0, places=6)

    def test_ahrs_heading_west_is_180_degrees(self) -> None:
        self.robot.imu._on_imu(_make_imu(self.mod, mag_calibrated=True, mag_x=-1.0, mag_y=0.0))
        self.robot.odometry.set_orientation_fusion_alpha(1.0)
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=0.0))

        self.assertAlmostEqual(
            abs(self.robot.navigation.pose()[2]), 180.0, places=6
        )

    def test_ahrs_heading_south_is_minus_90_degrees(self) -> None:
        self.robot.imu._on_imu(_make_imu(self.mod, mag_calibrated=True, mag_x=0.0, mag_y=-1.0))
        self.robot.odometry.set_orientation_fusion_alpha(1.0)
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=0.0))

        self.assertAlmostEqual(self.robot.navigation.pose()[2], -90.0, places=6)

    def test_imu_freshness_controls_both_raw_heading_and_fusion(self):
        imu = self.robot.imu
        imu._on_imu(_make_imu(self.mod, mag_calibrated=True, mag_x=0, mag_y=1))
        self.assertTrue(imu.active())
        self.assertAlmostEqual(imu.heading_deg(), 90)
        self.robot.odometry.set_orientation_fusion_alpha(1)
        imu._imu_time -= 5
        self.assertFalse(imu.active())
        with self.assertRaisesRegex(RuntimeError, "IMU"):
            imu.heading_deg()
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=math.radians(20)))
        self.assertAlmostEqual(self.robot.navigation.pose()[2], 20)
        imu._on_imu(_make_imu(self.mod, mag_calibrated=False, mag_x=1, mag_y=0))
        self.assertFalse(imu.active())

    def test_alpha_zero_means_pure_odometry(self) -> None:
        self.robot.odometry.set_orientation_fusion_alpha(0.0)
        self.robot.imu._on_imu(_make_imu(self.mod, mag_calibrated=True, mag_x=0.0, mag_y=1.0))
        odom_theta = math.radians(30.0)
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=odom_theta))

        self.assertAlmostEqual(
            self.robot.navigation.pose()[2], math.degrees(odom_theta), places=6
        )

    def test_alpha_one_means_pure_ahrs(self) -> None:
        self.robot.odometry.set_orientation_fusion_alpha(1.0)
        mag_heading = math.atan2(1.0, 0.0)
        self.robot.imu._on_imu(_make_imu(self.mod, mag_calibrated=True, mag_x=0.0, mag_y=1.0))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=0.0))

        self.assertAlmostEqual(
            self.robot.navigation.pose()[2], math.degrees(mag_heading), places=6
        )

    def test_blend_formula_with_explicit_alpha(self) -> None:
        alpha = 0.3
        self.robot.odometry.set_orientation_fusion_alpha(alpha)

        mag_heading = math.atan2(1.0, 0.0)
        odom_theta = math.radians(10.0)
        self.robot.imu._on_imu(_make_imu(self.mod, mag_calibrated=True, mag_x=0.0, mag_y=1.0))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=odom_theta))

        diff = math.atan2(
            math.sin(mag_heading - odom_theta),
            math.cos(mag_heading - odom_theta),
        )
        expected_deg = math.degrees(odom_theta + alpha * diff)
        self.assertAlmostEqual(self.robot.navigation.pose()[2], expected_deg, places=6)

    def test_angle_wrap_ahrs_near_plus_pi_odom_near_minus_pi(self) -> None:
        alpha = 0.5
        self.robot.odometry.set_orientation_fusion_alpha(alpha)

        mag_deg = 175.0
        odom_deg = -175.0
        mag_rad = math.radians(mag_deg)
        odom_rad = math.radians(odom_deg)

        self.robot.imu._on_imu(_make_imu(
            self.mod, mag_calibrated=True,
            mag_x=math.cos(mag_rad), mag_y=math.sin(mag_rad),
        ))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=odom_rad))

        diff = math.atan2(
            math.sin(mag_rad - odom_rad),
            math.cos(mag_rad - odom_rad),
        )
        expected_deg = math.degrees(odom_rad + alpha * diff)
        self.assertAlmostEqual(self.robot.navigation.pose()[2], expected_deg, places=5)

        correction = self.robot.navigation.pose()[2] - odom_deg
        self.assertLess(abs(correction), 20.0)

    def test_angle_wrap_ahrs_near_minus_pi_odom_near_plus_pi(self) -> None:
        alpha = 0.5
        self.robot.odometry.set_orientation_fusion_alpha(alpha)

        mag_rad = math.radians(-175.0)
        odom_rad = math.radians(175.0)

        self.robot.imu._on_imu(_make_imu(
            self.mod, mag_calibrated=True,
            mag_x=math.cos(mag_rad), mag_y=math.sin(mag_rad),
        ))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=odom_rad))

        diff = math.atan2(
            math.sin(mag_rad - odom_rad),
            math.cos(mag_rad - odom_rad),
        )
        expected_deg = math.degrees(odom_rad + alpha * diff)
        self.assertAlmostEqual(self.robot.navigation.pose()[2], expected_deg, places=5)

        correction = self.robot.navigation.pose()[2] - math.degrees(odom_rad)
        self.assertLess(abs(correction), 20.0)

    def test_no_wrap_artifact_when_headings_agree(self) -> None:
        alpha = 0.5
        self.robot.odometry.set_orientation_fusion_alpha(alpha)
        theta = math.radians(45.0)

        self.robot.imu._on_imu(_make_imu(
            self.mod, mag_calibrated=True,
            mag_x=math.cos(theta), mag_y=math.sin(theta),
        ))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=theta))

        self.assertAlmostEqual(self.robot.navigation.pose()[2], 45.0, places=5)

    def test_latest_imu_message_takes_precedence(self) -> None:
        self.robot.odometry.set_orientation_fusion_alpha(1.0)

        self.robot.imu._on_imu(_make_imu(self.mod, mag_calibrated=True, mag_x=1.0, mag_y=0.0))
        self.robot.imu._on_imu(_make_imu(self.mod, mag_calibrated=True, mag_x=0.0, mag_y=1.0))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=0.0))

        self.assertAlmostEqual(self.robot.navigation.pose()[2], 90.0, places=6)

    def test_recalibration_replaces_stale_ahrs_heading(self) -> None:
        self.robot.odometry.set_orientation_fusion_alpha(0.5)

        self.robot.imu._on_imu(_make_imu(self.mod, mag_calibrated=True, mag_x=1.0, mag_y=0.0))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=0.0))
        self.assertAlmostEqual(self.robot.navigation.pose()[2], 0.0, places=5)

        self.robot.imu._on_imu(_make_imu(self.mod, mag_calibrated=False, mag_x=0.0, mag_y=1.0))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=math.radians(60.0)))
        self.assertAlmostEqual(self.robot.navigation.pose()[2], 60.0, places=5)

        self.robot.imu._on_imu(_make_imu(self.mod, mag_calibrated=True, mag_x=0.0, mag_y=1.0))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=math.radians(60.0)))
        self.assertAlmostEqual(self.robot.navigation.pose()[2], 75.0, places=5)

    def test_kinematics_callback_sets_pose_event(self) -> None:
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=0.0))
        x, y, theta = self.robot.odometry._pose
        self.assertAlmostEqual(theta, 0.0, places=6)

    def test_navigation_heading_is_independent_of_gps_availability(self) -> None:
        self.robot.odometry.set_orientation_fusion_alpha(0.5)
        self.robot.imu._on_imu(_make_imu(self.mod, mag_calibrated=True, mag_x=0.0, mag_y=1.0))
        odometry = make_kinematics(self.mod, theta=math.radians(20.0))
        self.robot.odometry._on_kinematics(odometry)

        self.assertAlmostEqual(self.robot.navigation.pose()[2], 55.0)
        self.assertAlmostEqual(self.robot.imu.heading_deg(), 90.0)

        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.1, y_m=0.2))
        self.robot.odometry._on_kinematics(odometry)
        self.assertAlmostEqual(self.robot.navigation.pose()[2], 55.0)
        self.assertAlmostEqual(self.robot.odometry.pose()[2], 20.0)

    def test_alpha_above_one_is_clamped_to_one(self) -> None:
        self.robot.odometry.set_orientation_fusion_alpha(5.0)
        self.assertEqual(self.robot.odometry._orientation_fusion.alpha, 1.0)

    def test_alpha_below_zero_is_clamped_to_zero(self) -> None:
        self.robot.odometry.set_orientation_fusion_alpha(-3.0)
        self.assertEqual(self.robot.odometry._orientation_fusion.alpha, 0.0)

    def test_alpha_boundary_values_are_accepted(self) -> None:
        self.robot.odometry.set_orientation_fusion_alpha(0.0)
        self.assertEqual(self.robot.odometry._orientation_fusion.alpha, 0.0)
        self.robot.odometry.set_orientation_fusion_alpha(1.0)
        self.assertEqual(self.robot.odometry._orientation_fusion.alpha, 1.0)

    def test_get_fused_orientation_returns_degrees_not_radians(self) -> None:
        self.robot.odometry.set_orientation_fusion_alpha(1.0)
        self.robot.imu._on_imu(_make_imu(self.mod, mag_calibrated=True, mag_x=0.0, mag_y=1.0))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=0.0))

        result = self.robot.navigation.pose()[2]
        self.assertGreater(result, 2.0)
        self.assertAlmostEqual(result, 90.0, places=5)


def _drive_robot(mod, node, *, imu_mag_x, imu_mag_y, mag_calibrated,
                 odom_theta, vx=0.0, vy=0.0, v_theta=0.0, strategy=None):
    from robot_fakes import reference_profile
    robot = mod.Robot(node, reference_profile())
    robot.imu._on_imu(_make_imu(
        mod, mag_calibrated=mag_calibrated, mag_x=imu_mag_x, mag_y=imu_mag_y,
    ))
    if strategy is not None:
        robot.odometry.set_orientation_fusion_strategy(strategy)
    kin = make_kinematics(mod, theta=odom_theta)
    kin.vx, kin.vy, kin.v_theta = vx, vy, v_theta
    robot.odometry._on_kinematics(kin)
    return robot


class FusedPurePursuitTests(RobotTestCase):
    PLANNER = PurePursuitPlanner(lookahead_dist=100.0, max_angular=2.0)
    WAYPOINTS_NORTH = __import__("numpy").array([[0.0, 200.0]])
    MAX_V = 100.0

    def setUp(self) -> None:
        self.node = FakeNode()

    def _velocity_from_fused(self, robot) -> tuple[float, float]:
        x, y, heading = robot.navigation.pose()
        theta_rad = math.radians(heading)
        return self.PLANNER.compute_velocity(
            pose=(x, y, theta_rad),
            waypoints=self.WAYPOINTS_NORTH,
            max_linear=self.MAX_V,
        )

    def _velocity_from_raw_odom(self, robot) -> tuple[float, float]:
        with robot._lock:
            x_mm, y_mm, odom_theta_rad = robot.odometry._pose
        return self.PLANNER.compute_velocity(
            pose=(x_mm, y_mm, odom_theta_rad),
            waypoints=self.WAYPOINTS_NORTH,
            max_linear=self.MAX_V,
        )

    def test_no_ahrs_fused_and_raw_commands_are_identical(self) -> None:
        robot = _drive_robot(
            self.mod, self.node,
            imu_mag_x=0.0, imu_mag_y=1.0, mag_calibrated=False,
            odom_theta=0.0,
        )
        lin_fused, ang_fused = self._velocity_from_fused(robot)
        lin_raw, ang_raw = self._velocity_from_raw_odom(robot)
        self.assertAlmostEqual(lin_fused, lin_raw, places=6)
        self.assertAlmostEqual(ang_fused, ang_raw, places=6)

    def test_fused_heading_changes_steering_command(self) -> None:
        robot_no_fusion = _drive_robot(
            self.mod, self.node,
            imu_mag_x=0.0, imu_mag_y=1.0, mag_calibrated=False,
            odom_theta=0.0,
        )
        _, ang_no_fusion = self._velocity_from_fused(robot_no_fusion)

        robot_fused = _drive_robot(
            self.mod, FakeNode(),
            imu_mag_x=0.0, imu_mag_y=1.0, mag_calibrated=True,
            odom_theta=0.0,
        )
        robot_fused.odometry.set_orientation_fusion_alpha(1.0)
        robot_fused.odometry._on_kinematics(make_kinematics(self.mod, theta=0.0))
        _, ang_fused = self._velocity_from_fused(robot_fused)

        self.assertLess(abs(ang_fused), abs(ang_no_fusion))

    def test_fused_heading_turns_correct_direction(self) -> None:
        robot_no_fusion = _drive_robot(
            self.mod, self.node,
            imu_mag_x=0.0, imu_mag_y=1.0, mag_calibrated=False,
            odom_theta=0.0,
        )
        _, ang_no_fusion = self._velocity_from_fused(robot_no_fusion)

        robot_fused = _drive_robot(
            self.mod, FakeNode(),
            imu_mag_x=0.0, imu_mag_y=1.0, mag_calibrated=True,
            odom_theta=0.0,
        )
        robot_fused.odometry.set_orientation_fusion_alpha(1.0)
        robot_fused.odometry._on_kinematics(make_kinematics(self.mod, theta=0.0))
        _, ang_fused = self._velocity_from_fused(robot_fused)

        self.assertGreater(ang_no_fusion, 0.0)
        self.assertAlmostEqual(ang_fused, 0.0, places=3)

    def test_higher_alpha_gives_more_heading_correction(self) -> None:
        headings = []
        for alpha in (0.0, 0.25, 0.5, 0.75, 1.0):
            robot = _drive_robot(
                self.mod, self.node,
                imu_mag_x=0.0, imu_mag_y=1.0, mag_calibrated=True,
                odom_theta=0.0,
            )
            robot.odometry.set_orientation_fusion_alpha(alpha)
            robot.odometry._on_kinematics(make_kinematics(self.mod, theta=0.0))
            headings.append(robot.navigation.pose()[2])

        self.assertTrue(all(a <= b for a, b in zip(headings, headings[1:])))
        self.assertAlmostEqual(headings[0], 0.0, places=5)
        self.assertAlmostEqual(headings[-1], 90.0, places=5)

    def test_alpha_extremes_produce_opposite_steering_demands(self) -> None:
        robot_no_correction = _drive_robot(
            self.mod, self.node,
            imu_mag_x=0.0, imu_mag_y=1.0, mag_calibrated=True,
            odom_theta=0.0,
        )
        robot_no_correction.odometry.set_orientation_fusion_alpha(0.0)
        robot_no_correction.odometry._on_kinematics(make_kinematics(self.mod, theta=0.0))
        _, ang_no = self._velocity_from_fused(robot_no_correction)

        robot_full = _drive_robot(
            self.mod, FakeNode(),
            imu_mag_x=0.0, imu_mag_y=1.0, mag_calibrated=True,
            odom_theta=0.0,
        )
        robot_full.odometry.set_orientation_fusion_alpha(1.0)
        robot_full.odometry._on_kinematics(make_kinematics(self.mod, theta=0.0))
        _, ang_full = self._velocity_from_fused(robot_full)

        self.assertGreater(ang_no, 0.0)
        self.assertAlmostEqual(ang_full, 0.0, places=3)
        self.assertGreater(ang_no, ang_full)

    def test_switching_strategy_changes_velocity_command(self) -> None:
        robot = _drive_robot(
            self.mod, self.node,
            imu_mag_x=0.0, imu_mag_y=1.0, mag_calibrated=True,
            odom_theta=0.0,
        )
        robot.odometry.set_orientation_fusion_alpha(0.0)
        robot.odometry._on_kinematics(make_kinematics(self.mod, theta=0.0))
        _, ang_before = self._velocity_from_fused(robot)

        robot.odometry.set_orientation_fusion_strategy(OrientationComplementaryFilter(alpha=1.0))
        robot.odometry._on_kinematics(make_kinematics(self.mod, theta=0.0))
        _, ang_after = self._velocity_from_fused(robot)

        self.assertNotAlmostEqual(ang_before, ang_after, places=3)


if __name__ == "__main__":
    unittest.main()
