from __future__ import annotations

import math
import threading
import types
import unittest
from unittest import mock

import numpy as np
from robot_fakes import FakePublisher, RobotTestCase

from robot.config import Wheel


class RobotApiTests(RobotTestCase):
    def test_diff_drive_uses_1_based_motor_numbers(self) -> None:
        self.robot.drive._set_velocity(100.0, 0.0)

        published = self.node.publishers["/dc_set_velocity"].published
        self.assertEqual(len(published), 2)
        self.assertEqual([msg.motor_number for msg in published], [1, 2])

    def test_body_velocity_auto_enables_drive_motors(self) -> None:
        self.robot.drive._set_velocity(100.0, 0.0)

        published = self.node.publishers["/dc_enable"].published
        self.assertEqual(len(published), 2)
        self.assertEqual([msg.motor_number for msg in published], [1, 2])
        self.assertTrue(
            all(msg.mode == int(self.hardware.DCMotorMode.VELOCITY) for msg in published)
        )

    def test_body_velocity_skips_reenable_when_drive_motors_are_already_enabled(self) -> None:
        enabled = int(self.hardware.DCMotorMode.VELOCITY)
        self.robot.motors._dc_state = types.SimpleNamespace(
            motors=[
                types.SimpleNamespace(mode=enabled),
                types.SimpleNamespace(mode=enabled),
                types.SimpleNamespace(mode=0),
                types.SimpleNamespace(mode=0),
            ]
        )

        self.robot.drive._set_velocity(100.0, 0.0)

        self.assertEqual(self.node.publishers["/dc_enable"].published, [])

    def test_diff_drive_mapping_is_configurable(self) -> None:
        self.use_drive(left=Wheel(3, False), right=Wheel(4, True))
        self.robot.drive._set_velocity(100.0, 0.0)

        published = self.node.publishers["/dc_set_velocity"].published
        self.assertEqual([msg.motor_number for msg in published], [3, 4])

    def test_high_level_velocity_respects_runtime_wheel_direction_flags(self) -> None:
        self.use_drive(left=Wheel(1, False), right=Wheel(2, False))
        self.node.publishers["/dc_set_velocity"].published.clear()
        self.robot.drive._set_velocity(100.0, 0.0)
        both_forward = self.node.publishers["/dc_set_velocity"].published
        self.assertGreater(both_forward[0].target_ticks, 0)
        self.assertGreater(both_forward[1].target_ticks, 0)

        self.use_drive(left=Wheel(1, True), right=Wheel(2, False))
        self.node.publishers["/dc_set_velocity"].published.clear()
        self.robot.drive._set_velocity(100.0, 0.0)
        mixed = self.node.publishers["/dc_set_velocity"].published
        self.assertLess(mixed[0].target_ticks, 0)
        self.assertGreater(mixed[1].target_ticks, 0)

    def test_profile_publishes_full_odom_param_snapshot(self) -> None:
        self.use_drive(wheel_diameter_mm=80.0)
        self.robot.odometry._configure(0)

        msg = self.node.publishers["/sys_odom_param_set"].published[-1]
        self.assertEqual(msg.wheel_diameter_mm, 80.0)
        self.assertEqual(msg.wheel_base_mm, 333.0)
        self.assertEqual(msg.initial_theta_deg, 90.0)
        self.assertEqual(msg.left_motor_number, 1)
        self.assertFalse(msg.left_motor_dir_inverted)
        self.assertEqual(msg.right_motor_number, 2)
        self.assertTrue(msg.right_motor_dir_inverted)

    def test_profile_geometry_stays_in_mm(self):
        self.use_drive(wheel_diameter_mm=76.2, wheel_spacing_mm=304.8)
        self.robot.odometry._configure(0)
        msg = self.node.publishers["/sys_odom_param_set"].published[-1]
        self.assertAlmostEqual(msg.wheel_diameter_mm, 76.2)
        self.assertAlmostEqual(msg.wheel_base_mm, 304.8)

    def test_request_odometry_parameters_publishes_query(self) -> None:
        self.robot.odometry._request_parameters()

        msg = self.node.publishers["/sys_odom_param_req"].published[-1]
        self.assertEqual(msg.target, 0xFF)

    def test_system_info_diag_and_config_are_cached(self) -> None:
        info = types.SimpleNamespace(firmware_major=1, dc_motor_count=4)
        config = types.SimpleNamespace(motor_dir_mask=3, neopixel_count=4)
        diag = types.SimpleNamespace(free_sram=1234, tx_dropped_frames=5)

        self.robot.system._on_sys_info(info)
        self.robot.system._on_sys_config(config)
        self.robot.system._on_sys_diag(diag)

        self.assertIs(self.robot.system._get_system_info(), info)
        self.assertIs(self.robot.system._get_system_config(), config)
        self.assertIs(self.robot.system._get_system_diag(), diag)

    def test_firmware_echo_cannot_replace_profile(self):
        odom = self.robot.odometry
        expected = odom._parameters()
        echo = types.SimpleNamespace(**expected)
        echo.wheel_diameter_mm = 82.5
        odom._on_odom_param_rsp(echo)
        self.assertEqual(odom._parameters(), expected)
        self.assertFalse(odom._odom_confirm_event.is_set())
        self.assertEqual(self.node.publishers["/sys_odom_param_set"].published, [])

    def test_change_in_any_parameter_revokes_confirmation(self):
        odom = self.robot.odometry
        for key, value in odom._parameters().items():
            with self.subTest(key=key):
                echo = types.SimpleNamespace(**odom._parameters())
                odom._on_odom_param_rsp(echo)
                self.assertTrue(odom._odom_confirm_event.is_set())
                setattr(echo, key, not value if isinstance(value, bool) else value + 1)
                odom._on_odom_param_rsp(echo)
                self.assertFalse(odom._odom_confirm_event.is_set())

    def test_matching_echo_tolerates_float32_roundoff(self):
        self.use_drive(wheel_spacing_mm=321.123)
        odom = self.robot.odometry
        msg = types.SimpleNamespace(**odom._parameters())
        msg.wheel_base_mm = float(np.float32(msg.wheel_base_mm))
        odom._on_odom_param_rsp(msg)
        self.assertTrue(odom._odom_confirm_event.is_set())
        self.assertEqual(self.node.publishers["/sys_odom_param_set"].published, [])

    def test_profile_confirmation_blocks_until_echo(self):
        odom = self.robot.odometry
        result = []
        sent = threading.Event()
        self.node.publishers["/sys_odom_param_set"].publish = lambda msg: sent.set()
        thread = threading.Thread(target=lambda: result.append(odom._configure(2.0)))
        thread.start()
        self.assertTrue(sent.wait(timeout=1))
        self.assertTrue(thread.is_alive())
        odom._on_odom_param_rsp(types.SimpleNamespace(**odom._parameters()))
        thread.join(timeout=1.0)
        self.assertEqual(result, [True])

    def test_profile_confirmation_timeout_ignores_earlier_echo(self):
        odom = self.robot.odometry
        odom._on_odom_param_rsp(types.SimpleNamespace(**odom._parameters()))
        self.assertFalse(odom._configure(0.01))

    def test_profile_confirmation_retries_query_only(self):
        odom = self.robot.odometry
        query = self.node.publishers["/sys_odom_param_req"]
        query.publish = lambda msg: odom._on_odom_param_rsp(
            types.SimpleNamespace(**odom._parameters())
        )
        self.assertTrue(odom._configure(1))
        self.assertEqual(len(self.node.publishers["/sys_odom_param_set"].published), 1)

    def test_request_pid_and_get_pid_cache(self) -> None:
        self.robot.motors._request_pid(2, self.hardware.DCPidLoop.VELOCITY)
        req = self.node.publishers["/dc_pid_req"].published[-1]
        self.assertEqual(req.motor_number, 2)
        self.assertEqual(req.loop_type, int(self.hardware.DCPidLoop.VELOCITY))

        rsp = types.SimpleNamespace(
            motor_number=2,
            loop_type=int(self.hardware.DCPidLoop.VELOCITY),
            kp=1.0,
            ki=2.0,
            kd=3.0,
            max_output=255.0,
            max_integral=1000.0,
        )
        self.robot.motors._on_dc_pid(rsp)
        self.assertIs(self.robot.motors.get_pid(2, self.hardware.DCPidLoop.VELOCITY), rsp)

    def test_request_step_config_and_get_step_config_cache(self) -> None:
        self.robot.steppers._request_step_config(3)
        req = self.node.publishers["/step_config_req"].published[-1]
        self.assertEqual(req.stepper_number, 3)

        rsp = types.SimpleNamespace(stepper_number=3, max_velocity=800, acceleration=1200)
        self.robot.steppers._on_step_config(rsp)
        self.assertIs(self.robot.steppers._get_step_config(3), rsp)

    def test_get_io_output_state_returns_cached_message(self) -> None:
        msg = types.SimpleNamespace(led_brightness=[0, 1, 2, 3, 4], neo_pixel_count=2)
        self.robot.leds._on_io_output(msg)
        self.assertIs(self.robot.leds._get_io_output_state(), msg)

    def test_zero_brightness_defaults_to_led_off_mode(self) -> None:
        self.robot.leds.set(1, 0)
        msg = self.node.publishers["/io_set_led"].published[-1]
        self.assertEqual(msg.led_id, 1)
        self.assertEqual(msg.brightness, 0)
        self.assertEqual(msg.mode, 0)

    def test_nonzero_brightness_defaults_to_steady_mode(self) -> None:
        self.robot.leds.set(1, 255)
        msg = self.node.publishers["/io_set_led"].published[-1]
        self.assertEqual(msg.mode, 1)
        self.assertEqual(msg.brightness, 255)

    def test_motion_handle_reports_finished(self) -> None:
        finished = threading.Event()
        cancel = threading.Event()
        handle = self.mod.MotionHandle(finished, cancel)

        self.assertFalse(handle.is_finished())
        self.assertFalse(handle.is_done())

        finished.set()

        self.assertTrue(handle.is_finished())
        self.assertTrue(handle.is_done())

    def test_blocking_navigation_returns_finished_handle(self) -> None:
        handle = self.robot.navigation._start_nav(lambda: None, blocking=True, timeout=0.1)

        self.assertIsInstance(handle, self.mod.MotionHandle)
        self.assertTrue(handle.is_finished())
        self.assertFalse(self.robot.navigation._is_moving())

    def test_finished_handle_releases_motion_slot_for_next_command(self) -> None:
        handle = self.robot.navigation._start_nav(lambda: None, blocking=False, timeout=0.1)

        self.assertTrue(handle.wait(timeout=0.1))
        self.assertTrue(handle.is_finished())
        self.assertFalse(self.robot.navigation._is_moving())

        next_handle = self.robot.navigation._start_nav(lambda: None, blocking=False, timeout=0.1)
        self.assertIsInstance(next_handle, self.mod.MotionHandle)

    def test_nav_drive_straight_reverse_uses_same_heading_correction_sign(self) -> None:
        self.robot.navigation._nav_cancel.clear()
        poses = iter(
            [
                (0.0, 0.0, 0.0),
                (0.0, 0.0, math.radians(10.0)),
            ]
        )
        commands: list[tuple[float, float]] = []

        self.robot.odometry._get_pose_mm = lambda: next(poses)
        self.robot.drive._send_body_velocity_mm = lambda linear, angular: commands.append(
            (linear, angular)
        )
        self.robot.navigation._sleep_with_cancel = lambda _seconds: False
        self.robot.drive._stop = lambda: None

        self.robot.drive._nav_drive_straight(-500.0, 200.0, 20.0)

        self.assertEqual(len(commands), 1)
        linear, angular = commands[0]
        self.assertLess(linear, 0.0)
        self.assertLess(angular, 0.0)

    def test_purepursuit_follow_path_requires_waypoints(self) -> None:
        with self.assertRaisesRegex(ValueError, "must not be empty"):
            self.robot.navigation._purepursuit_follow_path(
                [],
                velocity=100.0,
                lookahead=100.0,
                tolerance=20.0,
                blocking=False,
            )

    def test_purepursuit_follow_path_defaults_advance_radius_to_tolerance(self) -> None:
        with (
            mock.patch.object(self.robot.navigation, "_nav_follow_purepursuit_path") as nav_follow,
            mock.patch.object(
                self.robot.navigation,
                "_start_nav",
                side_effect=lambda target, blocking, timeout: (target(), "handle")[1],
            ),
        ):
            result = self.robot.navigation._purepursuit_follow_path(
                [(0.0, 0.0), (100.0, 0.0)],
                velocity=100.0,
                lookahead=100.0,
                tolerance=20.0,
                blocking=False,
            )

        self.assertEqual(result, "handle")
        nav_follow.assert_called_once_with(
            [(0.0, 0.0), (100.0, 0.0)],
            100.0,
            100.0,
            20.0,
            20.0,
            1.0,
        )

    def test_purepursuit_follow_path_accepts_explicit_advance_radius(self) -> None:
        with (
            mock.patch.object(self.robot.navigation, "_nav_follow_purepursuit_path") as nav_follow,
            mock.patch.object(
                self.robot.navigation,
                "_start_nav",
                side_effect=lambda target, blocking, timeout: (target(), "handle")[1],
            ),
        ):
            self.robot.navigation._purepursuit_follow_path(
                [(0.0, 0.0), (100.0, 0.0)],
                velocity=100.0,
                lookahead=100.0,
                tolerance=20.0,
                advance_radius=35.0,
                blocking=False,
            )

        nav_follow.assert_called_once_with(
            [(0.0, 0.0), (100.0, 0.0)],
            100.0,
            100.0,
            35.0,
            20.0,
            1.0,
        )

    def test_apf_follow_path_requires_waypoints(self) -> None:
        with self.assertRaisesRegex(ValueError, "must not be empty"):
            self.robot.navigation._apf_follow_path(
                [],
                velocity=100.0,
                lookahead=100.0,
                tolerance=20.0,
                repulsion_range=150.0,
                blocking=False,
            )

    def test_apf_follow_path_defaults_advance_radius_to_tolerance(self) -> None:
        with (
            mock.patch.object(self.robot.navigation, "_nav_follow_apf_path") as nav_follow,
            mock.patch.object(
                self.robot.navigation,
                "_start_nav",
                side_effect=lambda target, blocking, timeout: (target(), "handle")[1],
            ),
        ):
            result = self.robot.navigation._apf_follow_path(
                [(0.0, 0.0), (100.0, 0.0)],
                velocity=100.0,
                lookahead=100.0,
                tolerance=20.0,
                repulsion_range=150.0,
                blocking=False,
            )

        self.assertEqual(result, "handle")
        nav_follow.assert_called_once_with(
            [(0.0, 0.0), (100.0, 0.0)],
            100.0,
            100.0,
            20.0,
            20.0,
            150.0,
            1.0,
            500.0,
            self.robot.config.chassis.length_mm,
            0.0,
            self.robot.config.chassis.width_mm / 2,
        )

    def test_nav_follow_apf_path_uses_single_goal_planner(self) -> None:
        planner_instance = mock.Mock()
        planner_instance.navigate_to_goal.return_value = (42.0, -0.5)
        sent_commands: list[tuple[float, float]] = []

        self.robot.odometry._get_pose_mm = lambda: (10.0, 20.0, math.pi / 2.0)
        self.robot.lidar.obstacle_tracks = lambda include_unconfirmed=False: [
            {"id": 7, "x": 10.0, "y": 120.0, "radius": 75.0, "hits": 3}
        ]
        self.robot.drive._send_body_velocity_mm = lambda linear, angular: sent_commands.append(
            (linear, angular)
        )
        self.robot.navigation._sleep_with_cancel = lambda _seconds: False
        self.robot.drive._stop = lambda: None
        self.robot.navigation._nav_cancel.clear()

        with mock.patch(
            "robot.algorithms.path_planner.APFPlanner", return_value=planner_instance
        ) as planner_cls:
            self.robot.navigation._nav_follow_apf_path(
                [(500.0, 0.0), (1000.0, 0.0)],
                100.0,
                250.0,
                50.0,
                20.0,
                150.0,
                1.2,
                800.0,
                robot_front_mm=310.0,
                robot_rear_mm=90.0,
                robot_half_width_mm=125.0,
            )

        planner_cls.assert_called_once_with(
            max_linear=100.0,
            max_angular=1.2,
            repulsion_gain=800.0,
            repulsion_range=150.0,
            goal_tolerance=20.0,
            robot_front_mm=310.0,
            robot_rear_mm=90.0,
            robot_half_width_mm=125.0,
        )
        planner_instance.navigate_to_goal.assert_called_once()
        args, _kwargs = planner_instance.navigate_to_goal.call_args
        self.assertEqual(args[0], (10.0, 20.0, math.pi / 2.0))
        self.assertEqual(args[1], (500.0, 0.0))
        np.testing.assert_allclose(args[2], np.array([[10.0, 120.0, 75.0]]))
        self.assertEqual(sent_commands, [(42.0, -0.5)])

    def test_lapf_to_goal_starts_navigation_with_scaled_parameters(self) -> None:
        with (
            mock.patch.object(
                self.robot.navigation,
                "_start_nav",
                side_effect=lambda target, blocking, timeout: (target(), "handle")[1],
            ),
            mock.patch.object(self.robot.navigation, "_nav_lapf_to_goal") as nav_lapf,
        ):
            result = self.robot.navigation._lapf_to_goal(
                100.0,
                200.0,
                velocity=120.0,
                tolerance=25.0,
                leash_length_mm=300.0,
                repulsion_range_mm=500.0,
                target_speed_mm_s=220.0,
                blocking=False,
                repulsion_gain=900.0,
                attraction_gain=1.5,
                force_ema_alpha=0.4,
                inflation_margin_mm=200.0,
                leash_half_angle_deg=60.0,
            )

        self.assertEqual(result, "handle")
        nav_lapf.assert_called_once_with(
            (100.0, 200.0),
            120.0,
            25.0,
            300.0,
            500.0,
            220.0,
            1.0,
            900.0,
            1.5,
            0.4,
            200.0,
            60.0,
        )

    def test_lapf_to_goal_keeps_mm_defaults_unscaled_when_unit_is_inch(self) -> None:
        self.robot._unit = self.mod.Unit.INCH

        with (
            mock.patch.object(
                self.robot.navigation,
                "_start_nav",
                side_effect=lambda target, blocking, timeout: (target(), "handle")[1],
            ),
            mock.patch.object(self.robot.navigation, "_nav_lapf_to_goal") as nav_lapf,
        ):
            result = self.robot.navigation._lapf_to_goal(
                10.0,
                20.0,
                velocity=3.0,
                tolerance=1.0,
                blocking=False,
            )

        unit_scale = self.mod.Unit.INCH.value
        self.assertEqual(result, "handle")
        nav_lapf.assert_called_once_with(
            (10.0 * unit_scale, 20.0 * unit_scale),
            3.0 * unit_scale,
            1.0 * unit_scale,
            self.robot.navigation.LAPF_LEASH_LENGTH_MM,
            self.robot.navigation.LAPF_REPULSION_RANGE_MM,
            self.robot.navigation.LAPF_TARGET_SPEED_MM_S,
            1.0,
            self.robot.navigation.LAPF_REPULSION_GAIN,
            self.robot.navigation.LAPF_ATTRACTION_GAIN,
            self.robot.navigation.LAPF_FORCE_EMA_ALPHA,
            self.robot.navigation.LAPF_INFLATION_MARGIN_MM,
            self.robot.navigation.LAPF_LEASH_HALF_ANGLE_DEG,
        )

    def test_publish_virtual_target_emits_active_and_clear_messages(self) -> None:
        publisher = FakePublisher("/virtual_target")
        self.robot._ros.virtual_target = publisher

        self.robot.navigation._set_virtual_target_world_mm((320.0, 180.0))
        self.robot.navigation._set_virtual_target_world_mm(None)

        self.assertEqual(len(publisher.published), 2)
        active_msg = publisher.published[0]
        clear_msg = publisher.published[1]
        self.assertTrue(active_msg.active)
        self.assertEqual(active_msg.x, 320.0)
        self.assertEqual(active_msg.y, 180.0)
        self.assertFalse(clear_msg.active)

    def test_scan_publishes_world_points_without_starting_motion(self) -> None:
        publisher = self.node.publishers["/lidar_world_points"]
        (on_scan,) = self.node.subscriptions["/scan"]
        self.robot.odometry._fused_x_mm = 10.0
        self.robot.odometry._fused_y_mm = 20.0
        self.robot.odometry._fused_theta = math.pi / 2.0

        on_scan(types.SimpleNamespace(
            angle_min=0, angle_increment=math.pi / 2, range_min=0.05, range_max=10,
            ranges=[0.2, 0.2, math.inf, 0.08, 7],
        ))

        self.assertEqual(len(publisher.published), 1)
        msg = publisher.published[0]
        np.testing.assert_allclose(msg.xs, [10.0, -190.0])
        np.testing.assert_allclose(msg.ys, [220.0, 20.0])
        self.assertEqual(msg.robot_x, 10.0)
        self.assertEqual(msg.robot_y, 20.0)
        self.assertEqual(msg.robot_theta, math.pi / 2.0)

    def test_publish_obstacle_tracks_emits_confirmed_tracks_only(self) -> None:
        publisher = FakePublisher("/obstacle_tracks")
        self.robot._ros.obstacle_tracks = publisher
        self.robot.lidar.obstacle_tracks = lambda include_unconfirmed=False: [
            {"id": 2, "x": 300.0, "y": 50.0, "radius": 75.0, "hits": 2}
        ]

        self.robot.lidar._publish_obstacle_tracks()

        self.assertEqual(len(publisher.published), 1)
        msg = publisher.published[0]
        self.assertEqual(len(msg.obstacles), 1)
        self.assertEqual(msg.obstacles[0].id, 2)
        self.assertEqual(msg.obstacles[0].x, 300.0)
        self.assertEqual(msg.obstacles[0].y, 50.0)
        self.assertEqual(msg.obstacles[0].radius, 75.0)

    def test_unit_dependent_navigation_parameters_must_be_explicit(self) -> None:
        with self.assertRaises(TypeError):
            self.robot.navigation._move_to(100.0, 0.0, 100.0)

        with self.assertRaises(TypeError):
            self.robot.navigation._move_by(100.0, 0.0, 100.0)

        with self.assertRaises(TypeError):
            self.robot.navigation._purepursuit_follow_path(
                [(0.0, 0.0), (100.0, 0.0)], velocity=100.0
            )

    def test_purepursuit_follow_path_rejects_overlapping_motion(self) -> None:
        self.robot.navigation._nav_thread = types.SimpleNamespace(is_alive=lambda: True)

        with self.assertRaisesRegex(RuntimeError, "Another motion is still running"):
            self.robot.navigation._purepursuit_follow_path(
                [(0.0, 0.0), (100.0, 0.0)],
                velocity=100.0,
                lookahead=100.0,
                tolerance=20.0,
                blocking=False,
            )

    def test_apf_follow_path_rejects_overlapping_motion(self) -> None:
        self.robot.navigation._nav_thread = types.SimpleNamespace(is_alive=lambda: True)

        with self.assertRaisesRegex(RuntimeError, "Another motion is still running"):
            self.robot.navigation._apf_follow_path(
                [(0.0, 0.0), (100.0, 0.0)],
                velocity=100.0,
                lookahead=100.0,
                tolerance=20.0,
                repulsion_range=150.0,
                blocking=False,
            )

    def test_straight_moves_preserve_direction_and_blocking_mode(self) -> None:
        for move, distance, blocking in (
            (self.robot.drive._move_forward, 100.0, False),
            (self.robot.drive._move_backward, -100.0, True),
        ):
            with (
                self.subTest(move=move.__name__),
                mock.patch.object(self.robot.navigation, "_start_nav") as start,
                mock.patch.object(self.robot.drive, "_nav_drive_straight") as drive,
            ):
                handle = move(100.0, 50.0, tolerance=10.0, blocking=blocking, timeout=2.0)
                self.assertIs(handle, start.return_value)
                start.assert_called_once_with(mock.ANY, blocking, 2.0)
                target = start.call_args.args[0]
                target()
                drive.assert_called_once_with(distance, 50.0, 10.0)

    def test_set_obstacles_converts_current_unit_to_mm(self) -> None:
        self.robot._unit = self.mod.Unit.INCH

        self.robot.lidar._set_obstacles([(1.0, 2.0)])

        np.testing.assert_allclose(self.robot.lidar._get_obstacles_mm(), [(25.4, 50.8)])
        self.assertEqual(self.robot.lidar._get_obstacles(), [(1.0, 2.0)])

    def test_obstacle_provider_is_combined_with_cached_obstacles(self) -> None:
        self.robot.lidar._set_obstacles([(10.0, 20.0)])
        self.robot.lidar._set_obstacle_provider(lambda: [(30.0, -40.0)])

        np.testing.assert_allclose(
            self.robot.lidar._get_obstacles_mm(),
            [(10.0, 20.0), (30.0, -40.0)],
        )
        self.assertEqual(self.robot.lidar._get_obstacles(), [(10.0, 20.0), (30.0, -40.0)])

    def test_path_progress_does_not_finish_early_on_closed_loop(self) -> None:
        remaining = [
            (0.0, 0.0),
            (0.0, 100.0),
            (100.0, 100.0),
            (100.0, 0.0),
            (0.0, 0.0),
        ]

        advanced = self.robot.navigation._advance_remaining_path(
            remaining,
            x_mm=0.0,
            y_mm=0.0,
            advance_radius_mm=20.0,
        )

        self.assertEqual(
            advanced,
            [
                (0.0, 100.0),
                (100.0, 100.0),
                (100.0, 0.0),
                (0.0, 0.0),
            ],
        )

    def test_led_mode_enum_matches_firmware_contract(self) -> None:
        self.robot.leds._set_led(1, 128, mode=self.hardware.LEDMode.BREATHE)
        msg = self.node.publishers["/io_set_led"].published[-1]
        self.assertEqual(msg.mode, 3)
        self.assertEqual(msg.period_ms, 1000)
        self.assertEqual(msg.duty_cycle, 500)

    def test_blink_defaults_to_symmetric_duty_cycle(self) -> None:
        self.robot.leds._set_led(1, 255, mode=self.hardware.LEDMode.BLINK)
        msg = self.node.publishers["/io_set_led"].published[-1]
        self.assertEqual(msg.mode, 2)
        self.assertEqual(msg.period_ms, 1000)
        self.assertEqual(msg.duty_cycle, 500)

    def test_invalid_motor_number_fails_fast(self) -> None:
        with self.assertRaisesRegex(ValueError, "motor_id must be between 1 and 4"):
            self.robot.motors._set_motor_velocity(0, 100.0)

    def test_invalid_pid_loop_fails_fast(self) -> None:
        with self.assertRaisesRegex(ValueError, "loop_type must be one of"):
            self.robot.motors._request_pid(1, 2)

    def test_shutdown_stops_and_disables_drive_motors(self) -> None:
        self.robot.system._requested = True
        self.robot._shutdown()

        velocity_msgs = self.node.publishers["/dc_set_velocity"].published
        disable_msgs = self.node.publishers["/dc_enable"].published
        self.assertEqual([msg.motor_number for msg in velocity_msgs], [1, 2])
        self.assertTrue(all(msg.target_ticks == 0 for msg in velocity_msgs))
        self.assertEqual([msg.motor_number for msg in disable_msgs], [1, 2])
        self.assertTrue(
            all(msg.mode == int(self.hardware.DCMotorMode.DISABLED) for msg in disable_msgs)
        )

    def test_shutdown_sends_stop_only_once_without_resetting_faults(self):
        self.robot.system._requested = True
        self.robot.system._on_sys_state(types.SimpleNamespace(state=self.mod.FirmwareState.ESTOP))
        with mock.patch.object(self.robot.system, "_set_state") as set_state:
            self.robot._shutdown()
            self.robot._shutdown()
        set_state.assert_not_called()
        self.assertEqual([m.command for m in self.node.publishers["/sys_cmd"].published], [2])

    def test_button_edges_are_latched_in_subscription_callback(self) -> None:
        first = self.mod.IOInputState()
        first.button_mask = 0
        first.limit_mask = 0
        self.robot._on_io_input(first)

        pressed = self.mod.IOInputState()
        pressed.button_mask = 0b1
        pressed.limit_mask = 0
        self.robot._on_io_input(pressed)

        self.assertTrue(self.robot.buttons.pressed(1))
        self.assertTrue(self.robot.buttons.was_pressed(1))
        self.assertFalse(self.robot.buttons.was_pressed(1))

    def test_dc_waits_check_the_requested_motor(self) -> None:
        modes = self.hardware.DCMotorMode
        motors = [types.SimpleNamespace(position=0, mode=modes.HOMING) for _ in range(4)]
        motors[3] = types.SimpleNamespace(position=123, mode=modes.DISABLED)
        self.robot.motors._dc_state = types.SimpleNamespace(motors=motors)
        with mock.patch("time.sleep"):
            self.assertTrue(self.robot.motors._wait_dc_position(4, 123, 0, 0.01))
            self.assertTrue(self.robot.motors._wait_dc_not_homing(4, 0.01))

    def test_stepper_wait_requires_motion_before_idle(self) -> None:
        states = self.hardware.StepperMotionState
        # Only stepper 4 moves. Its first idle reading predates the command.
        stepper = mock.Mock()
        readings = mock.PropertyMock(side_effect=[states.IDLE, states.CRUISE, states.IDLE])
        type(stepper).motion_state = readings
        self.robot.steppers._step_state = types.SimpleNamespace(
            steppers=[None, None, None, stepper]
        )
        with mock.patch("time.sleep"):
            self.assertTrue(self.robot.steppers._wait_stepper_idle(4, timeout=1.0))
        self.assertEqual(readings.call_count, 3)


if __name__ == "__main__":
    unittest.main()
