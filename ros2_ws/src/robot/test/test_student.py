import math
import os
import runpy
import tempfile
import time
import unittest
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

from robot_fakes import FakeNode, RobotTestCase, make_kinematics, make_tag

from robot import config as profile


class ProfileTests(unittest.TestCase):
    def setUp(self):
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.root = Path(root.name)
        (self.root / "robots").mkdir()
        self.source = (profile.ROOT / "robots/reference.yaml").read_text()
        self.path = self.root / "robots/my_robot.yaml"
        self.path.write_text(self.source)
        self.enterContext(mock.patch.object(profile, "ROOT", self.root))
        self.enterContext(mock.patch.object(profile, "SESSION", self.root / "session"))
        self.enterContext(mock.patch.dict(os.environ, NUEVO_ROBOT_CONFIG="my_robot.yaml"))

    def test_invalid_profile(self):
        for old, new in [
            ("name: NUEVO", "name: first\nname: second"),
            ("differential", "omni"),
            ("motor: 2", "motor: 1"),
            ("motor: 1", "motor: 0"),
            ("inverted: true", "inverted: 1"),
            ("333", ".nan"),
            ("74", "-1"),
            ("6000", "100"),
            ("tag_id", "unknown"),
            ("wheel_spacing_mm: 333", ""),
        ]:
            with self.subTest(new=new), self.assertRaises(ValueError):
                self.path.write_text(self.source.replace(old, new))
                profile.load_profile()

    def test_session_rejects_changed_or_different_robot(self):
        initial = profile.load_profile(start_session=True)
        self.assertEqual(initial.drive.wheel_diameter_mm, 74)
        with self.assertRaisesRegex(ValueError, "Session uses"):
            profile.load_profile("other.yaml")
        self.path.write_text(self.source.replace("333", "310"))
        with self.assertRaisesRegex(ValueError, "Restart"):
            profile.load_profile()
        self.assertEqual(profile.load_profile(start_session=True).drive.wheel_spacing_mm, 310)

    def test_pi_sensor_relaunch_accepts_only_valid_sensor_changes(self):
        with mock.patch.dict(
            os.environ, NUEVO_MOCK="0", NUEVO_SIM="0", NUEVO_MOCK_LIDAR="0",
            NUEVO_AUTOSTART_SENSORS="0",
        ):
            profile.load_profile(start_session=True)
            edited = self.source.replace("vision:\n    enabled: false", "vision:\n    enabled: true")
            self.path.write_text(edited)
            with self.assertRaisesRegex(ValueError, "sensors.launch"):
                profile.load_profile()
            profile.load_profile(reload_sensors=True)
            self.assertTrue(profile.load_profile().sensors.vision.enabled)
            for changed in (
                edited.replace("333", "310"),
                edited.replace("288", "290"),
                edited.replace("name: NUEVO", "name: other"),
                edited.replace("enabled: true", "enabled: 1"),
            ):
                self.path.write_text(changed)
                with self.assertRaises(ValueError):
                    profile.load_profile(reload_sensors=True)
                self.assertEqual(profile.SESSION.read_text(), edited)

    def test_managed_sensors_keep_the_original_profile(self):
        profile.load_profile(start_session=True)
        self.path.write_text(self.source.replace("yaw_deg: 0", "yaw_deg: 90"))
        for setting in ("NUEVO_MOCK", "NUEVO_SIM", "NUEVO_AUTOSTART_SENSORS"):
            with mock.patch.dict(os.environ, {
                "NUEVO_MOCK": "0", "NUEVO_SIM": "0", "NUEVO_MOCK_LIDAR": "0",
                "NUEVO_AUTOSTART_SENSORS": "0", setting: "1",
            }):
                with self.assertRaisesRegex(ValueError, "Restart"):
                    profile.load_profile(reload_sensors=True)
                self.assertEqual(profile.SESSION.read_text(), self.source)

    def test_older_profiles_default_to_vision_disabled(self):
        self.path.write_text(self.source.split("  vision:")[0])
        self.assertFalse(profile.load_profile().sensors.vision.enabled)

    def test_cannot_select_program_outside_folder(self):
        programs = self.root / "programs"
        programs.mkdir()
        (self.root / "other.py").touch()
        (programs / "link.py").symlink_to(self.root / "other.py")
        for name in ["../other.py", "/other.py", "link.py", "main.yaml"]:
            with self.subTest(name=name), self.assertRaises(ValueError):
                profile.project_file("programs", name, ".py")


class StudentTests(RobotTestCase):
    def setUp(self):
        from robot import Robot

        self.node = FakeNode()
        with mock.patch.dict(os.environ, NUEVO_ROBOT_CONFIG=""):
            base = profile.load_profile("reference.yaml")
        drive = replace(
            base.drive,
            left=profile.Wheel(4, True),
            right=profile.Wheel(3, False),
            wheel_diameter_mm=82,
            wheel_spacing_mm=290,
        )
        self.robot = Robot(self.node, replace(base, drive=drive))
        self.robot.system._set_state = mock.Mock(side_effect=self.state)

    def state(self, state, error_flags=0):
        self.robot.system._on_sys_state(
            SimpleNamespace(state=state, error_flags=error_flags, warning_flags=0, uptime_ms=12345)
        )
        return True

    def assert_passive(self):
        published = {p.topic for p in self.node.publishers.values() if p.published}
        self.assertFalse(published - {"/lidar_world_points"})
        self.robot.system._set_state.assert_not_called()

    def test_observing_running_robot_is_passive_even_on_interrupt_and_signal_loss(self):
        self.state(2)
        self.robot.odometry._on_kinematics(
            SimpleNamespace(x=0, y=0, theta=0, vx=0, vy=0, v_theta=0)
        )
        self.robot.lidar._on_lidar(
            SimpleNamespace(
                angle_min=0, angle_increment=0.1, range_min=0.15, range_max=6, ranges=[0.5]
            )
        )
        self.assertEqual(self.robot.lidar.points(), [(500, 0)])
        starter = runpy.run_path(str(profile.project_file("programs", "main.py", ".py")))
        with (
            mock.patch("rclpy.ok", return_value=True, create=True),
            mock.patch.object(self.robot, "sleep", side_effect=KeyboardInterrupt),
            mock.patch("builtins.print") as output,
            self.assertRaises(KeyboardInterrupt),
        ):
            starter["run"](self.robot)
        output.assert_called_once_with("Uptime 12345 ms", flush=True)
        self.robot.system._status_time -= 5
        with self.assertRaisesRegex(RuntimeError, "sys_state"):
            self.robot.ok()
        self.robot._shutdown()
        self.assert_passive()

    def test_sensor_profile_applies_offsets_and_filters_tags(self):
        from robot import Robot

        base = self.robot.config
        sensors = replace(
            base.sensors,
            lidar=replace(base.sensors.lidar, x_mm=20, yaw_deg=90),
            imu=profile.Imu(True),
            gps=profile.Gps(True, 7, 40, 0),
        )
        node = FakeNode()
        robot = Robot(node, replace(base, sensors=sensors))
        robot.odometry._on_kinematics(SimpleNamespace(x=0, y=0, theta=0, vx=0, vy=0, v_theta=0))
        self.assertFalse(robot.imu.active())
        with self.assertRaisesRegex(RuntimeError, "IMU"):
            robot.imu.heading_deg()
        self.assertAlmostEqual(robot.navigation.pose()[2], 0)
        robot.lidar._on_lidar(
            SimpleNamespace(
                angle_min=0,
                angle_increment=0.1,
                range_min=0.05,
                range_max=10,
                ranges=[0.5, 0.08, 7],
            )
        )
        self.assertEqual(len(robot.lidar.points()), 1)
        x, y = robot.lidar.points()[0]
        self.assertAlmostEqual(x, 20)
        self.assertAlmostEqual(y, 500)
        (frame,) = node.publishers["/lidar_world_points"].published
        self.assertAlmostEqual(frame.xs[0], 20)
        self.assertAlmostEqual(frame.ys[0], 500)
        tag = SimpleNamespace(x=1.0, y=0.5, tag_id=8)
        robot.gps._on_tag_detections(SimpleNamespace(detections=[tag]))
        self.assertFalse(robot.gps.active())
        tag.tag_id = 7
        robot.gps._on_tag_detections(SimpleNamespace(detections=[tag]))
        self.assertTrue(robot.gps.active())
        self.assertEqual(robot.gps.position(), (960, 500))

    def test_only_configured_sensor_callbacks_are_wired(self):
        from robot import Robot

        sensors = self.robot.config.sensors
        self.assertIn("/scan", self.node.subscriptions)
        self.assertNotIn("/sensor_imu", self.node.subscriptions)
        self.assertNotIn("/tag_detections", self.node.subscriptions)
        node = FakeNode()
        custom = replace(
            sensors,
            lidar=replace(sensors.lidar, enabled=False),
            imu=profile.Imu(True),
            gps=profile.Gps(True, 12, 0, 0),
        )
        robot = Robot(node, replace(self.robot.config, sensors=custom))
        self.assertNotIn("/scan", node.subscriptions)
        self.assertNotIn("/lidar_world_points", node.publishers)
        self.assertEqual(node.subscriptions["/sensor_imu"], [robot.imu._on_imu])
        self.assertEqual(node.subscriptions["/tag_detections"], [robot.gps._on_tag_detections])
        self.assertNotIn("/vision/detections", node.subscriptions)
        robot.vision.enable()
        robot.vision.enable()
        self.assertEqual(
            node.subscriptions["/vision/detections"], [robot.vision._on_vision_detections]
        )

    def test_buttons_and_limits_share_one_subscription_but_have_independent_events(self):
        self.state(1)
        (on_input,) = self.node.subscriptions["/io_input_state"]
        buttons, limits = self.robot.buttons, self.robot.limits
        on_input(SimpleNamespace(button_mask=1, limit_mask=1))
        self.assertTrue(buttons.pressed(1))
        self.assertTrue(limits.triggered(1))
        self.assertTrue(limits.wait_for(1, timeout_s=0))
        self.assertFalse(limits.was_triggered(1))
        self.assertFalse(buttons.was_pressed(1))
        on_input(SimpleNamespace(button_mask=0, limit_mask=0))
        on_input(SimpleNamespace(button_mask=512, limit_mask=128))
        on_input(SimpleNamespace(button_mask=0, limit_mask=0))
        self.assertFalse(buttons.wait_for(10, timeout_s=0))
        self.assertTrue(buttons.was_pressed(10, consume=False))
        self.assertTrue(buttons.was_pressed(10))
        self.assertFalse(buttons.was_pressed(10))
        self.assertTrue(limits.was_triggered(8))
        self.assertFalse(limits.was_triggered(8))
        with self.assertRaises(ValueError):
            limits.triggered(9)
        with self.assertRaises(ValueError):
            buttons.wait_for(11)

    def test_waits_check_status_and_clean_up_after_a_fault(self):
        self.start()
        self.assertFalse(self.robot.limits.wait_for(2, timeout_s=0.001))
        with self.assertRaises(ValueError):
            self.robot.buttons.wait_for(1, timeout_s=-1)
        self.state(4)
        with self.assertRaisesRegex(RuntimeError, "RUNNING"):
            self.robot.buttons.wait_for(1, timeout_s=1)
        self.assertFalse(self.robot.buttons._waiters)
        self.assertFalse(self.robot.limits._waiters)

    def test_wait_for_catches_a_short_press_without_consuming_the_edge(self):
        self.state(1)
        (on_input,) = self.node.subscriptions["/io_input_state"]
        on_input(SimpleNamespace(button_mask=0, limit_mask=0))

        def press_then_release():
            on_input(SimpleNamespace(button_mask=1, limit_mask=0))
            on_input(SimpleNamespace(button_mask=0, limit_mask=0))
            return True

        with mock.patch.object(self.robot, "ok", side_effect=press_then_release):
            self.assertTrue(self.robot.buttons.wait_for(1, timeout_s=0.1))
        self.assertFalse(self.robot.buttons.pressed(1))
        self.assertTrue(self.robot.buttons.was_pressed(1))

    def test_pose_velocity_and_gps_expire_independently(self):
        self.state(1)
        with self.assertRaisesRegex(RuntimeError, "GPS"):
            self.robot.gps.position()
        self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=1, y_m=2))
        kin = make_kinematics(self.mod, x=80, y=40)
        kin.vx, kin.vy, kin.v_theta = 12.0, 34.0, math.pi / 2
        self.robot.odometry._on_kinematics(kin)
        self.assertEqual(self.robot.odometry.velocity(), (12, 34, 90))
        self.assertEqual(self.robot.gps.position(), (1000, 2000))
        self.assertEqual(self.robot.odometry.pose(), (80, 40, 0))
        self.assertEqual(self.robot.navigation.pose(), (172, 236, 0))
        self.robot.gps._gps_last_time -= 5
        self.assertFalse(self.robot.gps.active())
        with self.assertRaisesRegex(RuntimeError, "GPS"):
            self.robot.gps.position()
        self.assertEqual(self.robot.navigation.pose(), (172, 236, 0))
        self.robot.odometry._pose_time -= 5
        with self.assertRaisesRegex(RuntimeError, "kinematics"):
            self.robot.odometry.velocity()
        self.assertFalse(self.robot.odometry.wait_for_pose_update(timeout_s=0))

    def test_map_keeps_full_scan_when_tracking_nearest_points(self):
        self.start()
        self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=2000))
        lidar = self.robot.lidar
        lidar.OBSTACLE_TRACK_MAX_INPUT_POINTS = 2
        scan = SimpleNamespace(
            ranges=[1.5, 0.9, 0.3, 0.6], angle_min=0, angle_increment=0, range_min=0.1, range_max=6
        )
        with mock.patch.object(lidar._obstacle_tracker, "update", return_value=[]) as update:
            self.node.subscriptions["/scan"][0](scan)
        (frame,) = self.node.publishers["/lidar_world_points"].published
        self.assertEqual(frame.xs, [3500, 2900, 2300, 2600])
        self.assertEqual(update.call_args.args[0].tolist(), [[2300, 0], [2600, 0]])

    def test_empty_lidar_is_valid_until_the_scan_expires(self):
        self.start()
        lidar = self.robot.lidar
        lidar._on_lidar(SimpleNamespace(
            ranges=[], angle_min=0, angle_increment=0.01, range_min=0.1, range_max=6
        ))
        self.assertEqual(lidar.points(), [])
        self.assertEqual(lidar.obstacle_tracks(), [])
        (frame,) = self.node.publishers["/lidar_world_points"].published
        self.assertEqual((frame.xs, frame.ys), ([], []))
        lidar._scan_time -= 5
        for read in (lidar.points, lidar.obstacle_tracks):
            with self.assertRaisesRegex(RuntimeError, "scan"):
                read()

    def test_vision_distinguishes_missing_empty_and_stale_frames(self):
        vision = self.robot.vision
        vision.enable()
        (on_frame,) = self.node.subscriptions["/vision/detections"]
        self.assertFalse(vision.active())
        with self.assertRaisesRegex(RuntimeError, "vision"):
            vision.detections()
        frame = SimpleNamespace(detections=[], image_width=640, image_height=480)
        on_frame(frame)
        self.assertTrue(vision.active())
        self.assertEqual(vision.detections(), [])
        self.assertFalse(vision.has_detection("cone"))
        frame.detections.append(SimpleNamespace(
            class_name="cone", confidence=0.9, x=10, y=20, width=12, height=34,
            attribute_names=["color"], attribute_values=["orange"], attribute_scores=[0.8],
        ))
        on_frame(frame)
        self.assertTrue(vision.has_detection("cone"))
        self.assertFalse(vision.has_detection("cone", min_confidence=0.95))
        self.assertEqual(vision.image_size(), (640, 480))
        vision.detections("cone")[0]["attributes"].clear()
        self.assertEqual(vision.attribute("cone", "color"), "orange")
        vision._vision_last_time -= 5
        self.assertFalse(vision.active())
        with self.assertRaisesRegex(RuntimeError, "vision"):
            vision.has_detection("cone")
        with self.assertRaisesRegex(RuntimeError, "vision"):
            vision.attribute("cone", "color")

    def test_power_returns_plain_values_when_available(self):
        self.assertIsNone(self.robot.system.power())
        readings = dict(battery_mv=12000, rail_5v_mv=4999, servo_rail_mv=6100)
        self.robot.system._on_sys_power(SimpleNamespace(**readings))
        self.assertEqual(self.robot.system.power(), readings)

    def test_profile_cannot_be_swapped_after_wiring(self):
        with self.assertRaises(AttributeError):
            self.robot.config = replace(self.robot.config, name="different")

    def test_manual_velocity_requires_start_and_finite_values(self):
        with self.assertRaisesRegex(RuntimeError, "start"):
            self.robot.drive.set_velocity(100, 0)
        self.start()
        for linear, angular in [(float("nan"), 0), (0, float("inf"))]:
            with self.assertRaises(ValueError):
                self.robot.drive.set_velocity(linear, angular)
        self.assertFalse(self.node.publishers["/dc_enable"].published)
        self.assertFalse(self.node.publishers["/dc_set_velocity"].published)

    def test_rejects_fault_and_motion_before_start(self):
        for state, errors in [(0, 0), (1, 1), (2, 0), (3, 0), (4, 0)]:
            self.state(state, errors)
            with self.assertRaises(RuntimeError):
                self.robot.system.start()
        with self.assertRaisesRegex(RuntimeError, "start"):
            self.robot.drive.move(10)
        for action in [
            self.robot.motors.set_rpm,
            self.robot.servos.set_angle,
            self.robot.steppers.move,
        ]:
            with self.assertRaisesRegex(RuntimeError, "start"):
                action(1, 10)
        self.robot._shutdown()
        self.assert_passive()

    def test_unconfirmed_profile_keeps_controller_idle(self):
        self.state(1)
        with (
            mock.patch.object(self.robot.odometry, "_configure", return_value=False),
            self.assertRaisesRegex(RuntimeError, "confirm"),
        ):
            self.robot.system.start()
        self.robot._shutdown()
        self.assert_passive()

    def start(self):
        self.state(1)
        self.robot._ros.odom_param.publish = self.robot.odometry._on_odom_param_rsp
        self.robot.system.start()
        self.robot.system._set_state.assert_called_once_with(self.mod.FirmwareState.RUNNING)

    def input_buttons(self, level):
        self.robot._on_io_input(SimpleNamespace(button_mask=level, limit_mask=0))

    def run_example(self, filename, *buttons):
        self.state(1)
        self.robot._ros.odom_param.publish = self.robot.odometry._on_odom_param_rsp
        levels = iter(buttons)
        now = time.monotonic()
        level = 0

        def update_button(seconds):
            nonlocal now, level
            now += seconds
            level = next(levels, level)
            self.input_buttons(level)
            self.state(2 if self.robot.system._started else 1)

        with (
            mock.patch("time.monotonic", side_effect=lambda: now),
            mock.patch.object(self.robot, "sleep", side_effect=update_button),
        ):
            example = profile.project_file("programs", f"examples/{filename}", ".py")
            runpy.run_path(str(example))["run"](self.robot)

    def run_station(self, *buttons):
        self.run_example("13_station_signal.py", *buttons)

    def test_blocking_drive_examples_stay_idle_when_start_times_out(self):
        for name in ("07_differential_drive", "08_odometry", "10_obstacle_avoidance"):
            with self.subTest(name=name), mock.patch.object(
                self.robot.buttons, "wait_for", return_value=False
            ):
                self.run_example(name + ".py")
                self.assert_passive()

    def test_path_stays_idle_on_timeout_held_start_or_cancel(self):
        for levels in ((0,), (0, 1), (0, 1, 0, 2), (1, 0)):
            with self.subTest(levels=levels):
                self.input_buttons(levels[0])
                self.run_example("09_path_following.py", *levels)
                self.assert_passive()

    def test_path_stop_tap_zeros_both_wheels(self):
        def reset(_msg):
            self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=math.pi / 2))

        send = self.robot.drive.set_velocity

        def tap_after_command(linear, angular):
            send(linear, angular)
            self.input_buttons(2)
            self.input_buttons(0)

        with (
            mock.patch.object(self.robot._ros.odom, "publish", reset),
            mock.patch.object(self.robot.drive, "set_velocity", side_effect=tap_after_command) as drive,
        ):
            self.run_example("09_path_following.py", 0, 1, 0)
        drive.assert_called_once()
        linear, angular = drive.call_args.args
        self.assertAlmostEqual(linear, 100)
        self.assertAlmostEqual(angular, 0)
        speeds = [m.target_ticks for m in self.robot._ros.dc_vel.published]
        self.assertTrue(any(speeds))
        self.assertEqual(speeds[-2:], [0, 0])

    def test_path_stops_on_stale_pose(self):
        def reset(_msg):
            self.robot.odometry._on_kinematics(make_kinematics(self.mod, theta=math.pi / 2))

        with (
            mock.patch.object(self.robot._ros.odom, "publish", reset),
            self.assertRaisesRegex(RuntimeError, "sensor_kinematics"),
        ):
            self.run_example("09_path_following.py", 0, 1, 0)
        speeds = [m.target_ticks for m in self.robot._ros.dc_vel.published]
        self.assertTrue(any(speeds))
        self.assertEqual(speeds[-2:], [0, 0])

    def test_station_requires_a_press_and_release(self):
        for level in (0, 1, 0):
            self.robot._on_io_input(SimpleNamespace(button_mask=level, limit_mask=0))
        self.run_station(0)
        self.run_station(0, 1)
        self.assert_passive()

    def test_station_skips_the_signal_on_drive_timeout(self):
        with (
            mock.patch.object(self.robot.drive, "move", side_effect=TimeoutError),
            self.assertRaises(TimeoutError),
        ):
            self.run_station(0, 1, 0)
        self.assertFalse(self.robot._ros.srv_en.published)
        self.assertFalse(self.robot._ros.led.published)

    def test_station_moves_then_signals(self):
        with mock.patch.object(self.robot.drive, "move") as move:
            self.run_station(0, 1, 0)
        move.assert_called_once_with(200, speed_mm_s=60, timeout_s=6)
        pulses = [(m.channel, m.pulse_us) for m in self.robot._ros.srv_set.published]
        self.assertEqual(pulses, [(1, 1500), (1, 1550), (1, 1500)])
        self.assertFalse(self.robot._ros.srv_en.published[-1].enable)
        self.assertEqual([m.brightness for m in self.robot._ros.led.published], [255, 0])

    def test_drive_mapping_and_stop_without_fault_reset(self):
        self.start()
        self.robot.drive.set_velocity(100, 0)
        motors = self.node.publishers["/dc_set_velocity"].published
        self.assertEqual([(m.motor_number, m.target_ticks) for m in motors], [(4, -558), (3, 558)])
        self.state(4)
        with self.assertRaisesRegex(RuntimeError, "RUNNING"):
            self.robot.drive.move(100)
        self.robot._shutdown()
        self.assertEqual([m.command for m in self.node.publishers["/sys_cmd"].published], [2])
        self.robot.system._set_state.assert_called_once()

    def test_motor_rpm_ignores_wheel_size_and_inversion(self):
        self.start()
        self.robot.motors.set_rpm(4, 60)
        self.robot.motors.set_rpm(1, -12.5)
        self.robot.motors.set_rpm(1, 0)
        commands = self.node.publishers["/dc_set_velocity"].published
        self.assertEqual(
            [(m.motor_number, m.target_ticks) for m in commands],
            [(4, 1440), (1, -300), (1, 0)],
        )

    def test_invalid_motor_commands_never_enable_a_motor(self):
        self.start()
        for channel, rpm in [(0, 10), (5, 10), (1, math.inf), (1, math.nan), (1, 1e20)]:
            with self.subTest(channel=channel, rpm=rpm), self.assertRaises(ValueError):
                self.robot.motors.set_rpm(channel, rpm)
        for distance, speed in [(math.inf, 10), (math.nan, 10), (10, 0), (-10, -10)]:
            with self.assertRaises(ValueError):
                self.robot.drive.move(distance, speed)
        self.assertFalse(self.node.publishers["/dc_enable"].published)
        self.assertFalse(self.node.publishers["/dc_set_velocity"].published)

    def test_public_move_drives_in_both_directions_and_stops(self):
        self.start()
        for distance in (120, -120):
            self.robot.odometry._on_kinematics(make_kinematics(self.mod))
            commands = self.node.publishers["/dc_set_velocity"].published
            commands.clear()

            def arrive(dt):
                self.robot.odometry._on_kinematics(make_kinematics(self.mod, x=distance))
                return True

            with mock.patch.object(self.robot.navigation, "_sleep_with_cancel", arrive):
                self.robot.drive.move(distance, speed_mm_s=100, timeout_s=1)
            direction = 1 if distance > 0 else -1
            self.assertEqual(
                [msg.target_ticks for msg in commands], [-558 * direction, 558 * direction, 0, 0]
            )

    def test_wrong_drive_echo_revokes_motion_without_resending(self):
        self.start()
        mismatch = SimpleNamespace(**self.robot.odometry._parameters())
        mismatch.left_motor_number = 1
        with mock.patch.object(self.robot._ros.odom_param, "publish") as resend:
            self.robot.odometry._on_odom_param_rsp(mismatch)
            resend.assert_not_called()
        with self.assertRaisesRegex(RuntimeError, "drive settings"):
            self.robot.motors.set_rpm(4, 50)

    def test_matching_heading_alone_does_not_confirm_reset(self):
        self.start()
        self.robot.odometry._request_reset()
        msg = SimpleNamespace(x=200, y=100, theta=1.57, vx=0, vy=0, v_theta=0)
        self.robot.odometry._on_kinematics(msg)
        self.assertFalse(self.robot.odometry._wait_for_odometry_reset(0))
        msg.x = msg.y = 0
        self.robot.odometry._on_kinematics(msg)
        self.assertTrue(self.robot.odometry._wait_for_odometry_reset(0))

    def test_motion_requires_current_pose_and_lidar_and_cancels_on_timeout(self):
        self.start()
        self.robot.odometry._pose_time = time.monotonic() - 10
        with self.assertRaisesRegex(RuntimeError, "kinematics"):
            self.robot.drive.move(100)
        self.robot.odometry._pose_time = time.monotonic()
        with self.assertRaisesRegex(RuntimeError, "scan"):
            self.robot.navigation.navigate_to(0, 100)
        with self.assertRaises(TimeoutError):
            self.robot.drive.move(100, timeout_s=0.02)
        self.assertFalse(self.robot.navigation._is_moving())
        self.assertEqual(self.node.publishers["/dc_set_velocity"].published[-1].target_ticks, 0)
