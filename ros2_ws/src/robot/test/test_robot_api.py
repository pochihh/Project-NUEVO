from __future__ import annotations

import math
import threading
import time
import types
import unittest
from unittest import mock

import numpy as np

from robot_fakes import FakePublisher, RobotTestCase


class RobotApiTests(RobotTestCase):
    def test_diff_drive_uses_1_based_motor_numbers(self) -> None:
        self.robot.set_velocity(100.0, 0.0)

        published = self.node.publishers["/dc_set_velocity"].published
        self.assertEqual(len(published), 2)
        self.assertEqual([msg.motor_number for msg in published], [1, 2])

    def test_body_velocity_auto_enables_drive_motors(self) -> None:
        self.robot.set_velocity(100.0, 0.0)

        published = self.node.publishers["/dc_enable"].published
        self.assertEqual(len(published), 2)
        self.assertEqual([msg.motor_number for msg in published], [1, 2])
        self.assertTrue(all(msg.mode == int(self.hardware_map.DCMotorMode.VELOCITY) for msg in published))

    def test_body_velocity_skips_reenable_when_drive_motors_are_already_enabled(self) -> None:
        enabled = int(self.hardware_map.DCMotorMode.VELOCITY)
        self.robot._dc_state = types.SimpleNamespace(
            motors=[
                types.SimpleNamespace(mode=enabled),
                types.SimpleNamespace(mode=enabled),
                types.SimpleNamespace(mode=0),
                types.SimpleNamespace(mode=0),
            ]
        )

        self.robot.set_velocity(100.0, 0.0)

        self.assertEqual(self.node.publishers["/dc_enable"].published, [])

    def test_diff_drive_mapping_is_configurable(self) -> None:
        self.robot.set_drive_wheels(3, 4)
        self.robot.set_velocity(100.0, 0.0)

        published = self.node.publishers["/dc_set_velocity"].published
        self.assertEqual([msg.motor_number for msg in published], [3, 4])

    def test_high_level_velocity_respects_runtime_wheel_direction_flags(self) -> None:
        self.robot.set_odometry_parameters(
            left_motor_dir_inverted=False,
            right_motor_dir_inverted=False,
            timeout=0,
        )
        self.node.publishers["/dc_set_velocity"].published.clear()
        self.robot.set_velocity(100.0, 0.0)
        both_forward = self.node.publishers["/dc_set_velocity"].published
        self.assertGreater(both_forward[0].target_ticks, 0)
        self.assertGreater(both_forward[1].target_ticks, 0)

        self.robot.set_odometry_parameters(
            left_motor_dir_inverted=True,
            right_motor_dir_inverted=False,
            timeout=0,
        )
        self.node.publishers["/dc_set_velocity"].published.clear()
        self.robot.set_velocity(100.0, 0.0)
        mixed = self.node.publishers["/dc_set_velocity"].published
        self.assertLess(mixed[0].target_ticks, 0)
        self.assertGreater(mixed[1].target_ticks, 0)

    def test_set_wheel_diameter_publishes_full_odom_param_snapshot(self) -> None:
        self.robot.set_wheel_diameter_mm(80.0)

        msg = self.node.publishers["/sys_odom_param_set"].published[-1]
        self.assertEqual(msg.wheel_diameter_mm, 80.0)
        self.assertEqual(msg.wheel_base_mm, 333.0)
        self.assertEqual(msg.initial_theta_deg, 90.0)
        self.assertEqual(msg.left_motor_number, 1)
        self.assertFalse(msg.left_motor_dir_inverted)
        self.assertEqual(msg.right_motor_number, 2)
        self.assertTrue(msg.right_motor_dir_inverted)

    def test_set_odometry_parameters_uses_current_unit_for_geometry(self) -> None:
        self.robot.set_unit(self.mod.Unit.INCH)

        self.robot.set_odometry_parameters(
            wheel_diameter=3.0,
            wheel_base=12.0,
            timeout=0,
        )

        msg = self.node.publishers["/sys_odom_param_set"].published[-1]
        self.assertAlmostEqual(msg.wheel_diameter_mm, 76.2, places=6)
        self.assertAlmostEqual(msg.wheel_base_mm, 304.8, places=6)
        self.assertAlmostEqual(self.robot.get_odometry_parameters()["wheel_diameter_mm"], 76.2, places=6)
        self.assertAlmostEqual(self.robot.get_odometry_parameters()["wheel_base_mm"], 304.8, places=6)

    def test_request_odometry_parameters_publishes_query(self) -> None:
        self.robot.request_odometry_parameters()

        msg = self.node.publishers["/sys_odom_param_req"].published[-1]
        self.assertEqual(msg.target, 0xFF)

    def test_system_info_diag_and_config_are_cached(self) -> None:
        info = types.SimpleNamespace(firmware_major=1, dc_motor_count=4)
        config = types.SimpleNamespace(motor_dir_mask=3, neopixel_count=4)
        diag = types.SimpleNamespace(free_sram=1234, tx_dropped_frames=5)

        self.robot._on_sys_info(info)
        self.robot._on_sys_config(config)
        self.robot._on_sys_diag(diag)

        self.assertIs(self.robot.get_system_info(), info)
        self.assertIs(self.robot.get_system_config(), config)
        self.assertIs(self.robot.get_system_diag(), diag)

    def test_odom_param_response_updates_local_snapshot(self) -> None:
        msg = types.SimpleNamespace(
            wheel_diameter_mm=82.5,
            wheel_base_mm=345.0,
            initial_theta_deg=45.0,
            left_motor_number=3,
            left_motor_dir_inverted=True,
            right_motor_number=4,
            right_motor_dir_inverted=False,
        )

        self.robot._on_odom_param_rsp(msg)

        self.assertEqual(
            self.robot.get_odometry_parameters(),
            {
                "wheel_diameter_mm": 82.5,
                "wheel_base_mm": 345.0,
                "initial_theta_deg": 45.0,
                "left_motor_number": 3,
                "left_motor_dir_inverted": True,
                "right_motor_number": 4,
                "right_motor_dir_inverted": False,
            },
        )

    def test_odom_param_stale_firmware_echo_reasserts_user_config(self) -> None:
        self.robot.set_odometry_parameters(left_motor_id=3, right_motor_id=4, timeout=0)
        self.node.publishers["/sys_odom_param_set"].published.clear()

        firmware_echo = types.SimpleNamespace(
            wheel_diameter_mm=70.0,
            wheel_base_mm=300.0,
            initial_theta_deg=90.0,
            left_motor_number=1,
            left_motor_dir_inverted=False,
            right_motor_number=2,
            right_motor_dir_inverted=True,
        )
        self.robot._on_odom_param_rsp(firmware_echo)

        params = self.robot.get_odometry_parameters()
        self.assertEqual(params["left_motor_number"], 3)
        self.assertEqual(params["right_motor_number"], 4)

        reassert = self.node.publishers["/sys_odom_param_set"].published
        self.assertEqual(len(reassert), 1)
        self.assertEqual(reassert[0].left_motor_number, 3)
        self.assertEqual(reassert[0].right_motor_number, 4)

    def test_odom_param_matching_firmware_echo_is_silent(self) -> None:
        self.robot.set_odometry_parameters(left_motor_id=3, right_motor_id=4, timeout=0)
        self.node.publishers["/sys_odom_param_set"].published.clear()

        params = self.robot.get_odometry_parameters()
        matching_echo = types.SimpleNamespace(
            wheel_diameter_mm=params["wheel_diameter_mm"],
            wheel_base_mm=params["wheel_base_mm"],
            initial_theta_deg=params["initial_theta_deg"],
            left_motor_number=3,
            left_motor_dir_inverted=params["left_motor_dir_inverted"],
            right_motor_number=4,
            right_motor_dir_inverted=params["right_motor_dir_inverted"],
        )
        self.robot._on_odom_param_rsp(matching_echo)

        self.assertEqual(self.node.publishers["/sys_odom_param_set"].published, [])

    def test_set_odometry_parameters_blocking_confirmed(self) -> None:
        result_holder = []

        def _call_set() -> None:
            result_holder.append(
                self.robot.set_odometry_parameters(
                    left_motor_id=3,
                    right_motor_id=4,
                    timeout=2.0,
                )
            )

        thread = threading.Thread(target=_call_set)
        thread.start()
        thread.join(timeout=0.1)
        self.assertTrue(thread.is_alive(), "set_odometry_parameters returned before firmware echo")

        params = self.robot.get_odometry_parameters()
        self.robot._on_odom_param_rsp(types.SimpleNamespace(
            wheel_diameter_mm=params["wheel_diameter_mm"],
            wheel_base_mm=params["wheel_base_mm"],
            initial_theta_deg=params["initial_theta_deg"],
            left_motor_number=3,
            left_motor_dir_inverted=params["left_motor_dir_inverted"],
            right_motor_number=4,
            right_motor_dir_inverted=params["right_motor_dir_inverted"],
        ))

        thread.join(timeout=1.0)
        self.assertFalse(thread.is_alive(), "set_odometry_parameters did not unblock after echo")
        self.assertEqual(result_holder, [True])

    def test_set_odometry_parameters_blocking_timeout(self) -> None:
        result = self.robot.set_odometry_parameters(
            left_motor_id=3,
            right_motor_id=4,
            timeout=0.05,
        )
        self.assertFalse(result)

    def test_set_odometry_parameters_retries_until_matching_echo(self) -> None:
        result_holder = []

        def _call_set() -> None:
            result_holder.append(
                self.robot.set_odometry_parameters(
                    left_motor_id=3,
                    right_motor_id=4,
                    timeout=0.3,
                )
            )

        thread = threading.Thread(target=_call_set)
        thread.start()
        time.sleep(0.02)

        self.robot._on_odom_param_rsp(types.SimpleNamespace(
            wheel_diameter_mm=70.0,
            wheel_base_mm=300.0,
            initial_theta_deg=90.0,
            left_motor_number=1,
            left_motor_dir_inverted=False,
            right_motor_number=2,
            right_motor_dir_inverted=True,
        ))

        time.sleep(0.12)
        params = self.robot.get_odometry_parameters()
        self.robot._on_odom_param_rsp(types.SimpleNamespace(
            wheel_diameter_mm=params["wheel_diameter_mm"],
            wheel_base_mm=params["wheel_base_mm"],
            initial_theta_deg=params["initial_theta_deg"],
            left_motor_number=3,
            left_motor_dir_inverted=params["left_motor_dir_inverted"],
            right_motor_number=4,
            right_motor_dir_inverted=params["right_motor_dir_inverted"],
        ))

        thread.join(timeout=1.0)
        self.assertFalse(thread.is_alive(), "set_odometry_parameters did not unblock after retry")
        self.assertEqual(result_holder, [True])
        self.assertGreaterEqual(len(self.node.publishers["/sys_odom_param_req"].published), 2)

    def test_duplicate_odom_motor_pair_fails_fast(self) -> None:
        with self.assertRaisesRegex(ValueError, "must be different"):
            self.robot.set_odometry_parameters(left_motor_id=2, right_motor_id=2, timeout=0)

    def test_request_pid_and_get_pid_cache(self) -> None:
        self.robot.request_pid(2, self.hardware_map.DCPidLoop.VELOCITY)
        req = self.node.publishers["/dc_pid_req"].published[-1]
        self.assertEqual(req.motor_number, 2)
        self.assertEqual(req.loop_type, int(self.hardware_map.DCPidLoop.VELOCITY))

        rsp = types.SimpleNamespace(
            motor_number=2,
            loop_type=int(self.hardware_map.DCPidLoop.VELOCITY),
            kp=1.0,
            ki=2.0,
            kd=3.0,
            max_output=255.0,
            max_integral=1000.0,
        )
        self.robot._on_dc_pid(rsp)
        self.assertIs(self.robot.get_pid(2, self.hardware_map.DCPidLoop.VELOCITY), rsp)

    def test_request_step_config_and_get_step_config_cache(self) -> None:
        self.robot.request_step_config(3)
        req = self.node.publishers["/step_config_req"].published[-1]
        self.assertEqual(req.stepper_number, 3)

        rsp = types.SimpleNamespace(stepper_number=3, max_velocity=800, acceleration=1200)
        self.robot._on_step_config(rsp)
        self.assertIs(self.robot.get_step_config(3), rsp)

    def test_get_io_output_state_returns_cached_message(self) -> None:
        msg = types.SimpleNamespace(led_brightness=[0, 1, 2, 3, 4], neo_pixel_count=2)
        self.robot._on_io_output(msg)
        self.assertIs(self.robot.get_io_output_state(), msg)

    def test_zero_brightness_defaults_to_led_off_mode(self) -> None:
        self.robot.set_led(1, 0)
        msg = self.node.publishers["/io_set_led"].published[-1]
        self.assertEqual(msg.led_id, 1)
        self.assertEqual(msg.brightness, 0)
        self.assertEqual(msg.mode, 0)

    def test_nonzero_brightness_defaults_to_steady_mode(self) -> None:
        self.robot.set_led(1, 255)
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
        handle = self.robot._start_nav(lambda: None, blocking=True, timeout=0.1)

        self.assertIsInstance(handle, self.mod.MotionHandle)
        self.assertTrue(handle.is_finished())
        self.assertFalse(self.robot.is_moving())

    def test_finished_handle_releases_motion_slot_for_next_command(self) -> None:
        handle = self.robot._start_nav(lambda: None, blocking=False, timeout=0.1)

        self.assertTrue(handle.wait(timeout=0.1))
        self.assertTrue(handle.is_finished())
        self.assertFalse(self.robot.is_moving())

        next_handle = self.robot._start_nav(lambda: None, blocking=False, timeout=0.1)
        self.assertIsInstance(next_handle, self.mod.MotionHandle)

    def test_nav_drive_straight_reverse_uses_same_heading_correction_sign(self) -> None:
        self.robot._nav_cancel.clear()
        poses = iter([
            (0.0, 0.0, 0.0),
            (0.0, 0.0, math.radians(10.0)),
        ])
        commands: list[tuple[float, float]] = []

        self.robot._get_pose_mm = lambda: next(poses)
        self.robot._send_body_velocity_mm = lambda linear, angular: commands.append((linear, angular))
        self.robot._sleep_with_cancel = lambda _seconds: False
        self.robot.stop = lambda: None

        self.robot._nav_drive_straight(-500.0, 200.0, 20.0)

        self.assertEqual(len(commands), 1)
        linear, angular = commands[0]
        self.assertLess(linear, 0.0)
        self.assertLess(angular, 0.0)

    def test_purepursuit_follow_path_requires_waypoints(self) -> None:
        with self.assertRaisesRegex(ValueError, "must not be empty"):
            self.robot.purepursuit_follow_path(
                [],
                velocity=100.0,
                lookahead=100.0,
                tolerance=20.0,
                blocking=False,
            )

    def test_purepursuit_follow_path_defaults_advance_radius_to_tolerance(self) -> None:
        with mock.patch.object(self.robot, "_nav_follow_purepursuit_path") as nav_follow, \
             mock.patch.object(
                 self.robot,
                 "_start_nav",
                 side_effect=lambda target, blocking, timeout: (target(), "handle")[1],
             ):
            result = self.robot.purepursuit_follow_path(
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
        with mock.patch.object(self.robot, "_nav_follow_purepursuit_path") as nav_follow, \
             mock.patch.object(
                 self.robot,
                 "_start_nav",
                 side_effect=lambda target, blocking, timeout: (target(), "handle")[1],
             ):
            self.robot.purepursuit_follow_path(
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
            self.robot.apf_follow_path(
                [],
                velocity=100.0,
                lookahead=100.0,
                tolerance=20.0,
                repulsion_range=150.0,
                blocking=False,
            )

    def test_apf_follow_path_defaults_advance_radius_to_tolerance(self) -> None:
        with mock.patch.object(self.robot, "_nav_follow_apf_path") as nav_follow, \
             mock.patch.object(
                 self.robot,
                 "_start_nav",
                 side_effect=lambda target, blocking, timeout: (target(), "handle")[1],
             ):
            result = self.robot.apf_follow_path(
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
            400.0,
            100.0,
            200.0,
        )

    def test_nav_follow_apf_path_uses_single_goal_planner(self) -> None:
        planner_instance = mock.Mock()
        planner_instance.navigate_to_goal.return_value = (42.0, -0.5)
        sent_commands: list[tuple[float, float]] = []

        self.robot._get_pose_mm = lambda: (10.0, 20.0, math.pi / 2.0)
        self.robot.get_obstacle_tracks = lambda include_unconfirmed=False: [
            {"id": 7, "x": 10.0, "y": 120.0, "radius": 75.0, "hits": 3}
        ]
        self.robot._send_body_velocity_mm = lambda linear, angular: sent_commands.append((linear, angular))
        self.robot._sleep_with_cancel = lambda _seconds: False
        self.robot.stop = lambda: None
        self.robot._nav_cancel.clear()

        with mock.patch("robot.path_planner.APFPlanner", return_value=planner_instance) as planner_cls:
            self.robot._nav_follow_apf_path(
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
        with mock.patch.object(
            self.robot,
            "_start_nav",
            side_effect=lambda target, blocking, timeout: (target(), "handle")[1],
        ), mock.patch.object(self.robot, "_nav_lapf_to_goal") as nav_lapf:
            result = self.robot.lapf_to_goal(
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
        self.robot.set_unit(self.mod.Unit.INCH)

        with mock.patch.object(
            self.robot,
            "_start_nav",
            side_effect=lambda target, blocking, timeout: (target(), "handle")[1],
        ), mock.patch.object(self.robot, "_nav_lapf_to_goal") as nav_lapf:
            result = self.robot.lapf_to_goal(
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
            self.robot.LAPF_LEASH_LENGTH_MM,
            self.robot.LAPF_REPULSION_RANGE_MM,
            self.robot.LAPF_TARGET_SPEED_MM_S,
            1.0,
            self.robot.LAPF_REPULSION_GAIN,
            self.robot.LAPF_ATTRACTION_GAIN,
            self.robot.LAPF_FORCE_EMA_ALPHA,
            self.robot.LAPF_INFLATION_MARGIN_MM,
            self.robot.LAPF_LEASH_HALF_ANGLE_DEG,
        )

    def test_publish_virtual_target_emits_active_and_clear_messages(self) -> None:
        publisher = FakePublisher("/virtual_target")
        self.robot._pub_virtual_target = publisher

        self.robot._set_virtual_target_world_mm((320.0, 180.0))
        self.robot._set_virtual_target_world_mm(None)

        self.assertEqual(len(publisher.published), 2)
        active_msg = publisher.published[0]
        clear_msg = publisher.published[1]
        self.assertTrue(active_msg.active)
        self.assertEqual(active_msg.x, 320.0)
        self.assertEqual(active_msg.y, 180.0)
        self.assertFalse(clear_msg.active)

    def test_publish_lidar_world_projects_robot_frame_obstacles(self) -> None:
        publisher = FakePublisher("/lidar_world_points")
        self.robot._lidar_world_pub = publisher
        self.robot._obstacles_mm = np.array([[100.0, 0.0], [0.0, 100.0]], dtype=float)
        self.robot._fused_x_mm = 10.0
        self.robot._fused_y_mm = 20.0
        self.robot._fused_theta = math.pi / 2.0

        self.robot._publish_lidar_world()

        self.assertEqual(len(publisher.published), 1)
        msg = publisher.published[0]
        np.testing.assert_allclose(msg.xs, [10.0, -90.0])
        np.testing.assert_allclose(msg.ys, [120.0, 20.0])
        self.assertEqual(msg.robot_x, 10.0)
        self.assertEqual(msg.robot_y, 20.0)
        self.assertEqual(msg.robot_theta, math.pi / 2.0)

    def test_publish_obstacle_tracks_emits_confirmed_tracks_only(self) -> None:
        publisher = FakePublisher("/obstacle_tracks")
        self.robot._pub_obstacle_tracks = publisher
        self.robot.get_obstacle_tracks = lambda include_unconfirmed=False: [
            {"id": 2, "x": 300.0, "y": 50.0, "radius": 75.0, "hits": 2}
        ]

        self.robot._publish_obstacle_tracks()

        self.assertEqual(len(publisher.published), 1)
        msg = publisher.published[0]
        self.assertEqual(len(msg.obstacles), 1)
        self.assertEqual(msg.obstacles[0].id, 2)
        self.assertEqual(msg.obstacles[0].x, 300.0)
        self.assertEqual(msg.obstacles[0].y, 50.0)
        self.assertEqual(msg.obstacles[0].radius, 75.0)

    def test_unit_dependent_navigation_parameters_must_be_explicit(self) -> None:
        with self.assertRaises(TypeError):
            self.robot.move_to(100.0, 0.0, 100.0)

        with self.assertRaises(TypeError):
            self.robot.move_by(100.0, 0.0, 100.0)

        with self.assertRaises(TypeError):
            self.robot.purepursuit_follow_path([(0.0, 0.0), (100.0, 0.0)], velocity=100.0)

    def test_purepursuit_follow_path_rejects_overlapping_motion(self) -> None:
        self.robot._nav_thread = types.SimpleNamespace(is_alive=lambda: True)

        with self.assertRaisesRegex(RuntimeError, "Another motion is still running"):
            self.robot.purepursuit_follow_path(
                [(0.0, 0.0), (100.0, 0.0)],
                velocity=100.0,
                lookahead=100.0,
                tolerance=20.0,
                blocking=False,
            )

    def test_apf_follow_path_rejects_overlapping_motion(self) -> None:
        self.robot._nav_thread = types.SimpleNamespace(is_alive=lambda: True)

        with self.assertRaisesRegex(RuntimeError, "Another motion is still running"):
            self.robot.apf_follow_path(
                [(0.0, 0.0), (100.0, 0.0)],
                velocity=100.0,
                lookahead=100.0,
                tolerance=20.0,
                repulsion_range=150.0,
                blocking=False,
            )

    def test_straight_moves_preserve_direction_and_blocking_mode(self) -> None:
        for move, distance, blocking in (
            (self.robot.move_forward, 100.0, False),
            (self.robot.move_backward, -100.0, True),
        ):
            with self.subTest(move=move.__name__), mock.patch.object(
                self.robot, "_start_nav"
            ) as start, mock.patch.object(self.robot, "_nav_drive_straight") as drive:
                handle = move(100.0, 50.0, tolerance=10.0, blocking=blocking, timeout=2.0)
                self.assertIs(handle, start.return_value)
                start.assert_called_once_with(mock.ANY, blocking, 2.0)
                target = start.call_args.args[0]
                target()
                drive.assert_called_once_with(distance, 50.0, 10.0)

    def test_set_obstacles_converts_current_unit_to_mm(self) -> None:
        self.robot.set_unit(self.mod.Unit.INCH)

        self.robot.set_obstacles([(1.0, 2.0)])

        np.testing.assert_allclose(self.robot._get_obstacles_mm(), [(25.4, 50.8)])
        self.assertEqual(self.robot.get_obstacles(), [(1.0, 2.0)])

    def test_obstacle_provider_is_combined_with_cached_obstacles(self) -> None:
        self.robot.set_obstacles([(10.0, 20.0)])
        self.robot.set_obstacle_provider(lambda: [(30.0, -40.0)])

        np.testing.assert_allclose(
            self.robot._get_obstacles_mm(),
            [(10.0, 20.0), (30.0, -40.0)],
        )
        self.assertEqual(self.robot.get_obstacles(), [(10.0, 20.0), (30.0, -40.0)])

    def test_path_progress_does_not_finish_early_on_closed_loop(self) -> None:
        remaining = [
            (0.0, 0.0),
            (0.0, 100.0),
            (100.0, 100.0),
            (100.0, 0.0),
            (0.0, 0.0),
        ]

        advanced = self.robot._advance_remaining_path(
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
        self.robot.set_led(1, 128, mode=self.hardware_map.LEDMode.BREATHE)
        msg = self.node.publishers["/io_set_led"].published[-1]
        self.assertEqual(msg.mode, 3)
        self.assertEqual(msg.period_ms, 1000)
        self.assertEqual(msg.duty_cycle, 500)

    def test_blink_defaults_to_symmetric_duty_cycle(self) -> None:
        self.robot.set_led(1, 255, mode=self.hardware_map.LEDMode.BLINK)
        msg = self.node.publishers["/io_set_led"].published[-1]
        self.assertEqual(msg.mode, 2)
        self.assertEqual(msg.period_ms, 1000)
        self.assertEqual(msg.duty_cycle, 500)

    def test_invalid_motor_number_fails_fast(self) -> None:
        with self.assertRaisesRegex(ValueError, "motor_id must be between 1 and 4"):
            self.robot.set_motor_velocity(0, 100.0)

    def test_invalid_pid_loop_fails_fast(self) -> None:
        with self.assertRaisesRegex(ValueError, "loop_type must be one of"):
            self.robot.request_pid(1, 2)

    def test_shutdown_stops_and_disables_drive_motors(self) -> None:
        self.robot.shutdown()

        velocity_msgs = self.node.publishers["/dc_set_velocity"].published
        disable_msgs = self.node.publishers["/dc_enable"].published
        self.assertEqual([msg.motor_number for msg in velocity_msgs], [1, 2])
        self.assertTrue(all(msg.target_ticks == 0 for msg in velocity_msgs))
        self.assertEqual([msg.motor_number for msg in disable_msgs], [1, 2])
        self.assertTrue(all(msg.mode == int(self.hardware_map.DCMotorMode.DISABLED) for msg in disable_msgs))

    def test_shutdown_requests_idle_when_firmware_was_running(self) -> None:
        self.robot._sys_state = int(self.mod.FirmwareState.RUNNING)

        with mock.patch.object(self.robot, "set_state", return_value=True) as set_state:
            self.robot.shutdown()

        set_state.assert_called_once_with(self.mod.FirmwareState.IDLE, timeout=1.0)

    def test_button_edges_are_latched_in_subscription_callback(self) -> None:
        first = self.mod.IOInputState()
        first.button_mask = 0
        first.limit_mask = 0
        self.robot._on_io_input(first)

        pressed = self.mod.IOInputState()
        pressed.button_mask = 0b1
        pressed.limit_mask = 0
        self.robot._on_io_input(pressed)

        self.assertTrue(self.robot.get_button(1))
        self.assertTrue(self.robot.was_button_pressed(1))
        self.assertFalse(self.robot.was_button_pressed(1))

    def test_dc_waits_check_the_requested_motor(self) -> None:
        modes = self.hardware_map.DCMotorMode
        motors = [types.SimpleNamespace(position=0, mode=modes.HOMING) for _ in range(4)]
        motors[3] = types.SimpleNamespace(position=123, mode=modes.DISABLED)
        self.robot._dc_state = types.SimpleNamespace(motors=motors)
        with mock.patch("robot.robot_impl.hardware.time.sleep"):
            self.assertTrue(self.robot._wait_dc_position(4, 123, 0, 0.01))
            self.assertTrue(self.robot._wait_dc_not_homing(4, 0.01))

    def test_stepper_wait_requires_motion_before_idle(self) -> None:
        states = self.hardware_map.StepperMotionState
        # Only stepper 4 moves. Its first idle reading predates the command.
        stepper = mock.Mock()
        readings = mock.PropertyMock(side_effect=[states.IDLE, states.CRUISE, states.IDLE])
        type(stepper).motion_state = readings
        self.robot._step_state = types.SimpleNamespace(steppers=[None, None, None, stepper])
        with mock.patch("robot.robot_impl.hardware.time.sleep"):
            self.assertTrue(self.robot._wait_stepper_idle(4, timeout=1.0))
        self.assertEqual(readings.call_count, 3)


if __name__ == "__main__":
    unittest.main()
