from dataclasses import replace
import os
from pathlib import Path
import runpy
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest import mock

from robot_fakes import FakeNode, RobotTestCase
from robot import profile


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
            ("name: NUEVO", "name: first\nname: second"), ("differential", "omni"), ("motor: 2", "motor: 1"), ("motor: 1", "motor: 0"),
            ("inverted: true", "inverted: 1"), ("333", ".nan"), ("74", "-1"),
            ("6000", "100"), ("tag_id", "unknown"), ("wheel_spacing_mm: 333", ""),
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
        from robot.student import Robot
        self.node = FakeNode()
        with mock.patch.dict(os.environ, NUEVO_ROBOT_CONFIG=""):
            base = profile.load_profile("reference.yaml")
        drive = replace(base.drive, left=profile.Wheel(4, True), right=profile.Wheel(3, False),
                        wheel_diameter_mm=82, wheel_spacing_mm=290)
        self.robot = Robot(self.node, replace(base, drive=drive))
        self.c = self.robot._controller
        self.c.set_state = mock.Mock(side_effect=self.state)

    def state(self, state, error_flags=0):
        self.c._on_sys_state(SimpleNamespace(state=state, error_flags=error_flags,
                                             warning_flags=0, uptime_ms=12345))
        return True

    def assert_passive(self):
        self.assertFalse([p.topic for p in self.node.publishers.values() if p.published])
        self.c.set_state.assert_not_called()

    def test_observing_running_robot_is_passive_even_on_interrupt_and_signal_loss(self):
        self.state(2)
        self.c._on_kinematics(SimpleNamespace(x=0, y=0, theta=0, vx=0, vy=0, v_theta=0))
        self.c._on_lidar(SimpleNamespace(angle_min=0, angle_increment=0.1, range_min=0.15,
                                         range_max=6, ranges=[0.5]))
        self.assertEqual(self.robot.lidar.points(), [(500, 0)])
        starter = runpy.run_path(str(profile.project_file("programs", "main.py", ".py")))
        with mock.patch("rclpy.ok", return_value=True, create=True), \
                mock.patch.object(self.robot, "sleep", side_effect=KeyboardInterrupt), \
                mock.patch("builtins.print") as output, self.assertRaises(KeyboardInterrupt):
            starter["run"](self.robot)
        output.assert_called_once_with("Uptime 12345 ms", flush=True)
        self.c._status_time -= 5
        with self.assertRaisesRegex(RuntimeError, "sys_state"):
            self.robot.ok()
        self.robot.shutdown()
        self.assert_passive()

    def test_sensor_profile_applies_offsets_and_filters_tags(self):
        from robot.student import Robot
        base = self.robot.config
        sensors = replace(base.sensors, lidar=replace(base.sensors.lidar, x_mm=20, yaw_deg=90),
                          imu=profile.Imu(True), gps=profile.Gps(True, 7, 40, 0))
        robot = Robot(FakeNode(), replace(base, sensors=sensors))
        c = robot._controller
        c._on_kinematics(SimpleNamespace(x=0, y=0, theta=0, vx=0, vy=0, v_theta=0))
        self.assertAlmostEqual(robot.imu.heading_deg(), 0)
        c._on_lidar(SimpleNamespace(angle_min=0, angle_increment=0.1, range_min=0.05,
                                    range_max=10, ranges=[0.5, 0.08, 7]))
        self.assertEqual(len(robot.lidar.points()), 1)
        x, y = robot.lidar.points()[0]
        self.assertAlmostEqual(x, 20)
        self.assertAlmostEqual(y, 500)
        tag = SimpleNamespace(x=1.0, y=0.5, tag_id=8)
        c._on_tag_detections(SimpleNamespace(detections=[tag]))
        self.assertFalse(robot.gps.active())
        tag.tag_id = 7
        c._on_tag_detections(SimpleNamespace(detections=[tag]))
        self.assertTrue(robot.gps.active())
        self.assertAlmostEqual(c._gps_x_mm, 960)

    def test_rejects_fault_and_motion_before_start(self):
        for state, errors in [(0, 0), (1, 1), (2, 0), (3, 0), (4, 0)]:
            self.state(state, errors)
            with self.assertRaises(RuntimeError):
                self.robot.system.start()
        with self.assertRaisesRegex(RuntimeError, "start"):
            self.robot.drive.forward(10)
        for action in [self.robot.motors.set_velocity, self.robot.servos.set_angle,
                       self.robot.steppers.move]:
            with self.assertRaisesRegex(RuntimeError, "start"):
                action(1, 10)
        self.robot.shutdown()
        self.assert_passive()

    def test_unconfirmed_profile_keeps_controller_idle(self):
        self.state(1)
        with mock.patch.object(self.c, "set_odometry_parameters", return_value=False), \
                self.assertRaisesRegex(RuntimeError, "confirm"):
            self.robot.system.start()
        self.robot.shutdown()
        self.assert_passive()

    def start(self):
        self.state(1)
        self.c._odom_param_pub.publish = self.c._on_odom_param_rsp
        self.robot.system.start()
        self.c.set_state.assert_called_once_with(self.mod.FirmwareState.RUNNING)

    def test_drive_mapping_and_stop_without_fault_reset(self):
        self.start()
        self.c.set_velocity(100, 0)
        motors = self.node.publishers["/dc_set_velocity"].published
        self.assertEqual([(m.motor_number, m.target_ticks) for m in motors], [(4, -558), (3, 558)])
        self.state(4)
        with self.assertRaisesRegex(RuntimeError, "RUNNING"):
            self.robot.drive.forward(100)
        self.robot.shutdown()
        self.assertEqual([m.command for m in self.node.publishers["/sys_cmd"].published], [2])
        self.c.set_state.assert_called_once()

    def test_wrong_drive_echo_revokes_motion_without_resending(self):
        self.start()
        mismatch = SimpleNamespace(**self.c.get_odometry_parameters())
        mismatch.left_motor_number = 1
        with mock.patch.object(self.c, "_publish_odom_params") as resend:
            self.c._on_odom_param_rsp(mismatch)
            resend.assert_not_called()
        with self.assertRaisesRegex(RuntimeError, "drive settings"):
            self.robot.motors.set_velocity(4, 50)

    def test_matching_heading_alone_does_not_confirm_reset(self):
        self.start()
        self.c.reset_odometry()
        msg = SimpleNamespace(x=200, y=100, theta=1.57, vx=0, vy=0, v_theta=0)
        self.c._on_kinematics(msg)
        self.assertFalse(self.c.wait_for_odometry_reset(0))
        msg.x = msg.y = 0
        self.c._on_kinematics(msg)
        self.assertTrue(self.c.wait_for_odometry_reset(0))

    def test_motion_requires_current_pose_and_lidar_and_cancels_on_timeout(self):
        self.start()
        self.c._pose_time = time.monotonic() - 10
        with self.assertRaisesRegex(RuntimeError, "kinematics"):
            self.robot.drive.forward(100)
        self.c._pose_time = time.monotonic()
        with self.assertRaisesRegex(RuntimeError, "scan"):
            self.robot.navigation.avoid_to(0, 100)
        with self.assertRaises(TimeoutError):
            self.robot.drive.forward(100, timeout_s=0.02)
        self.assertFalse(self.c.is_moving())
        self.assertEqual(self.node.publishers["/dc_set_velocity"].published[-1].target_ticks, 0)
