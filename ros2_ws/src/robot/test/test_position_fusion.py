"""
test_position_fusion.py — unit tests for GPS-anchored position fusion
======================================================================
Tests cover:
  - No GPS: fused falls back to raw odometry
  - GPS active: complementary filter blends GPS toward fused position
  - Raw odometry remains available separately from fused/global pose
  - GPS stale: dead reckoning from last anchor rather than raw odometry
  - Anchor refresh: anchor updates on every fresh GPS tick
  - Alpha extremes: alpha=0 (pure odom) and alpha=1 (pure GPS)
  - API: get_odometry_pose(), get_pose(), get_fused_pose(), has_fused_pose(),
    set_position_fusion_alpha(), is_gps_active()

No ROS 2 installation is required — all dependencies are stubbed out.
"""

from __future__ import annotations

import math
import unittest

from robot_fakes import RobotTestCase, make_kinematics, make_tag


class PositionFusionTests(RobotTestCase):
    # ------------------------------------------------------------------
    # Initial state
    # ------------------------------------------------------------------

    def test_initial_fused_position_is_unavailable(self) -> None:
        self.assertIsNone(self.robot.odometry._get_fused_pose())
        self.assertFalse(self.robot.odometry._has_fused_pose())

    def test_initial_gps_not_active(self) -> None:
        self.assertFalse(self.robot.gps.active())

    # ------------------------------------------------------------------
    # No GPS ever → pure odometry fallback
    # ------------------------------------------------------------------

    def test_no_gps_pose_equals_raw_odometry(self) -> None:
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=300.0, y=150.0))
        x, y, _ = self.robot.odometry._get_pose()
        self.assertAlmostEqual(x, 300.0, places=4)
        self.assertAlmostEqual(y, 150.0, places=4)
        odom = self.robot.odometry._get_odometry_pose()
        self.assertAlmostEqual(odom[0], 300.0, places=4)
        self.assertAlmostEqual(odom[1], 150.0, places=4)
        self.assertIsNone(self.robot.odometry._get_fused_pose())
        self.assertFalse(self.robot.odometry._has_fused_pose())

    def test_no_gps_successive_moves_track_odometry(self) -> None:
        for odom_x in [0.0, 100.0, 250.0, 400.0]:
            self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=odom_x, y=0.0))
        x, y, _ = self.robot.odometry._get_pose()
        self.assertAlmostEqual(x, 400.0, places=4)
        self.assertAlmostEqual(y, 0.0, places=4)

    # ------------------------------------------------------------------
    # Tag body offset rotation (body frame: +x forward, +y left)
    # ------------------------------------------------------------------

    def test_tag_body_offset_forward_maps_to_world_x_at_zero_heading(self) -> None:
        self.use_gps_offset(100.0, 0.0)
        self.robot.odometry._fused_theta = 0.0

        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.5, y_m=0.3))

        # At heading 0: a tag 100 mm forward of the body origin sits at +X.
        # Robot center = tag position - rotated body offset.
        self.assertAlmostEqual(self.robot.gps._gps_x_mm, 400.0, places=4)
        self.assertAlmostEqual(self.robot.gps._gps_y_mm, 300.0, places=4)

    def test_tag_body_offset_left_maps_to_negative_world_x_at_ninety_degrees(self) -> None:
        self.use_gps_offset(0.0, 100.0)
        self.robot.odometry._fused_theta = math.pi / 2.0

        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.5, y_m=0.3))

        # At heading +90 deg: body +Y (left) rotates to world -X.
        # Robot center = tag position - (-100, 0) = tag position + (100, 0).
        self.assertAlmostEqual(self.robot.gps._gps_x_mm, 600.0, places=4)
        self.assertAlmostEqual(self.robot.gps._gps_y_mm, 300.0, places=4)

    def test_tag_body_offset_forward_maps_to_world_y_at_ninety_degrees(self) -> None:
        self.use_gps_offset(100.0, 0.0)
        self.robot.odometry._fused_theta = math.pi / 2.0

        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.5, y_m=0.3))

        # At heading +90 deg: body +X (forward) rotates to world +Y.
        # Robot center = tag position - (0, 100).
        self.assertAlmostEqual(self.robot.gps._gps_x_mm, 500.0, places=4)
        self.assertAlmostEqual(self.robot.gps._gps_y_mm, 200.0, places=4)

    # ------------------------------------------------------------------
    # GPS active — complementary filter blending
    # ------------------------------------------------------------------

    def test_alpha_one_fused_snaps_to_gps(self) -> None:
        # With alpha=1 and a GPS fix at (500, 300) mm arena frame (no offset),
        # the fused position must equal the GPS position regardless of odometry.
        self.robot.odometry.set_position_fusion_alpha(1.0)
        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.5, y_m=0.3))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=0.0, y=0.0))
        x, y, _ = self.robot.odometry._get_fused_pose()
        self.assertAlmostEqual(x, 500.0, places=3)
        self.assertAlmostEqual(y, 300.0, places=3)

    def test_alpha_zero_fused_equals_odometry_despite_gps(self) -> None:
        self.robot.odometry.set_position_fusion_alpha(0.0)
        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.5, y_m=0.3))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=100.0, y=50.0))
        x, y, _ = self.robot.odometry._get_fused_pose()
        self.assertAlmostEqual(x, 100.0, places=3)
        self.assertAlmostEqual(y, 50.0, places=3)

    def test_blend_formula_with_explicit_alpha(self) -> None:
        # fused = odom + alpha * (gps - odom)
        alpha = 0.3
        odom_x, odom_y = 100.0, 50.0
        gps_x_mm, gps_y_mm = 200.0, 150.0  # GPS frame = arena frame (no offset)

        self.robot.odometry.set_position_fusion_alpha(alpha)
        self.robot.gps._on_tag_detections(
            make_tag(self.mod, x_m=gps_x_mm / 1000.0, y_m=gps_y_mm / 1000.0)
        )
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=odom_x, y=odom_y))

        x, y, _ = self.robot.odometry._get_fused_pose()
        expected_x = odom_x + alpha * (gps_x_mm - odom_x)
        expected_y = odom_y + alpha * (gps_y_mm - odom_y)
        self.assertAlmostEqual(x, expected_x, places=3)
        self.assertAlmostEqual(y, expected_y, places=3)

    def test_gps_active_returns_true_after_fresh_fix(self) -> None:
        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.2, y_m=0.1))
        self.assertTrue(self.robot.gps.active())

    def test_get_pose_switches_to_fused_after_first_gps_fix(self) -> None:
        self.robot.odometry.set_position_fusion_alpha(1.0)
        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.5, y_m=0.3))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=100.0, y=50.0))

        self.assertTrue(self.robot.odometry._has_fused_pose())
        pose = self.robot.odometry._get_pose()
        fused = self.robot.odometry._get_fused_pose()
        odom = self.robot.odometry._get_odometry_pose()

        self.assertAlmostEqual(odom[0], 100.0, places=3)
        self.assertAlmostEqual(odom[1], 50.0, places=3)
        self.assertAlmostEqual(pose[0], fused[0], places=3)
        self.assertAlmostEqual(pose[1], fused[1], places=3)
        self.assertAlmostEqual(pose[0], 500.0, places=3)
        self.assertAlmostEqual(pose[1], 300.0, places=3)

    # ------------------------------------------------------------------
    # Anchor updates
    # ------------------------------------------------------------------

    def test_anchor_set_after_first_gps_fix(self) -> None:
        self.assertFalse(self.robot.odometry._pos_fusion._anchor_valid)
        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.3, y_m=0.2))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=0.0, y=0.0))
        self.assertTrue(self.robot.odometry._pos_fusion._anchor_valid)
        self.assertTrue(self.robot.odometry._has_fused_pose())

    def test_anchor_values_match_fused_position(self) -> None:
        self.robot.odometry.set_position_fusion_alpha(1.0)
        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.4, y_m=0.2))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=50.0, y=30.0))

        # With alpha=1 fused snaps to GPS; anchor must equal fused.
        x, y, _ = self.robot.odometry._get_fused_pose()
        self.assertAlmostEqual(self.robot.odometry._pos_fusion._anchor_x_mm, x, places=4)
        self.assertAlmostEqual(self.robot.odometry._pos_fusion._anchor_y_mm, y, places=4)

    def test_anchor_updates_on_each_gps_tick(self) -> None:
        self.robot.odometry.set_position_fusion_alpha(1.0)

        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.1, y_m=0.0))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=0.0, y=0.0))
        anchor_x_first = self.robot.odometry._pos_fusion._anchor_x_mm

        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.3, y_m=0.0))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=10.0, y=0.0))
        anchor_x_second = self.robot.odometry._pos_fusion._anchor_x_mm

        self.assertNotAlmostEqual(anchor_x_first, anchor_x_second, places=2)
        self.assertAlmostEqual(anchor_x_second, 300.0, places=3)

    # ------------------------------------------------------------------
    # Dead reckoning after GPS goes stale
    # ------------------------------------------------------------------

    def test_dead_reckoning_no_jump_at_stale_transition(self) -> None:
        # Deliver a GPS fix and establish an anchor.
        self.robot.odometry.set_position_fusion_alpha(1.0)
        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.5, y_m=0.0))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=0.0, y=0.0))
        x_before, y_before, _ = self.robot.odometry._get_fused_pose()

        # Expire GPS by pushing last_time into the past.
        self.robot.gps._gps_last_time = 0.0

        # Next kinematics tick — same odometry position, GPS now stale.
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=0.0, y=0.0))
        x_after, y_after, _ = self.robot.odometry._get_fused_pose()

        # No jump: dead reckoning from anchor with zero odometry delta = same position.
        self.assertAlmostEqual(x_after, x_before, places=3)
        self.assertAlmostEqual(y_after, y_before, places=3)

    def test_dead_reckoning_tracks_odometry_delta_from_anchor(self) -> None:
        # Anchor at (500, 0) mm with odom at (0, 0).
        self.robot.odometry.set_position_fusion_alpha(1.0)
        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.5, y_m=0.0))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=0.0, y=0.0))

        # GPS goes stale; robot moves +200 mm in odometry.
        self.robot.gps._gps_last_time = 0.0
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=200.0, y=0.0))
        x, y, _ = self.robot.odometry._get_fused_pose()

        # Fused must be anchor (500) + delta (200) = 700 mm.
        self.assertAlmostEqual(x, 700.0, places=3)
        self.assertAlmostEqual(y, 0.0, places=3)

    def test_dead_reckoning_is_better_than_raw_odometry(self) -> None:
        # Establish anchor at arena position (500, 0), odom at (100, 0).
        self.robot.odometry.set_position_fusion_alpha(1.0)
        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.5, y_m=0.0))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=100.0, y=0.0))

        # GPS stale; robot moves another 150 mm in odometry → odom now at 250.
        self.robot.gps._gps_last_time = 0.0
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=250.0, y=0.0))
        x_fused, _, _ = self.robot.odometry._get_fused_pose()

        # Dead reckoning: 500 + (250 - 100) = 650
        # Raw odometry would report 250 — 400 mm off from the true arena position.
        self.assertAlmostEqual(x_fused, 650.0, places=3)
        self.assertNotAlmostEqual(x_fused, 250.0, places=0)

    def test_gps_reacquisition_re_anchors_position(self) -> None:
        # Establish anchor, let GPS go stale, drift in odometry, then re-acquire.
        self.robot.odometry.set_position_fusion_alpha(1.0)
        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.5, y_m=0.0))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=0.0, y=0.0))

        self.robot.gps._gps_last_time = 0.0
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=200.0, y=0.0))

        # GPS re-acquires with a new absolute fix at (750, 0) mm.
        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.75, y_m=0.0))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=200.0, y=0.0))
        x, _, _ = self.robot.odometry._get_fused_pose()

        # Alpha=1 → snaps to new GPS fix.
        self.assertAlmostEqual(x, 750.0, places=3)

    # ------------------------------------------------------------------
    # is_gps_active()
    # ------------------------------------------------------------------

    def test_is_gps_active_false_after_timeout(self) -> None:
        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.1, y_m=0.0))
        self.robot.gps._gps_last_time = 0.0   # simulate stale GPS
        self.assertFalse(self.robot.gps.active())

    def test_has_fused_pose_can_remain_true_when_gps_is_stale(self) -> None:
        self.robot.odometry.set_position_fusion_alpha(1.0)
        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.5, y_m=0.0))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=0.0, y=0.0))
        self.robot.gps._gps_last_time = 0.0
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=50.0, y=0.0))
        self.assertFalse(self.robot.gps.active())
        self.assertTrue(self.robot.odometry._has_fused_pose())
        self.assertIsNotNone(self.robot.odometry._get_fused_pose())

    # ------------------------------------------------------------------
    # set_position_fusion_alpha() clamping
    # ------------------------------------------------------------------

    def test_fusion_alpha_above_one_clamped(self) -> None:
        self.robot.odometry.set_position_fusion_alpha(5.0)
        self.assertAlmostEqual(self.robot.odometry._pos_fusion.alpha, 1.0, places=6)

    def test_fusion_alpha_below_zero_clamped(self) -> None:
        self.robot.odometry.set_position_fusion_alpha(-2.0)
        self.assertAlmostEqual(self.robot.odometry._pos_fusion.alpha, 0.0, places=6)

    def test_fusion_alpha_boundary_values_accepted(self) -> None:
        self.robot.odometry.set_position_fusion_alpha(0.0)
        self.assertAlmostEqual(self.robot.odometry._pos_fusion.alpha, 0.0, places=6)
        self.robot.odometry.set_position_fusion_alpha(1.0)
        self.assertAlmostEqual(self.robot.odometry._pos_fusion.alpha, 1.0, places=6)

    # ------------------------------------------------------------------
    # Pose API consistency
    # ------------------------------------------------------------------

    def test_get_fused_pose_matches_get_pose(self) -> None:
        self.robot.odometry.set_position_fusion_alpha(0.5)
        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.4, y_m=0.2))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=100.0, y=50.0))

        fused = self.robot.odometry._get_fused_pose()
        pose  = self.robot.odometry._get_pose()
        self.assertAlmostEqual(fused[0], pose[0], places=5)
        self.assertAlmostEqual(fused[1], pose[1], places=5)

    def test_reset_odometry_clears_fused_pose_availability(self) -> None:
        self.robot.odometry.set_position_fusion_alpha(0.5)
        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0.4, y_m=0.2))
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=100.0, y=50.0))
        self.assertTrue(self.robot.odometry._has_fused_pose())

        self.robot.odometry._request_reset()

        self.assertFalse(self.robot.odometry._has_fused_pose())
        self.assertIsNone(self.robot.odometry._get_fused_pose())


if __name__ == "__main__":
    unittest.main()
