"""Distance limits in the optional GPS demo, using only in-memory telemetry."""

import unittest
from unittest import mock

from robot_fakes import RobotTestCase, make_kinematics, make_tag


class PositionFusionRuntimeTests(RobotTestCase):
    def setUp(self):
        super().setUp()
        from importlib.util import module_from_spec, spec_from_file_location

        from robot.config import project_file

        path = project_file("programs", "diagnostics/position_fusion_demo.py", ".py")
        spec = spec_from_file_location("position_fusion_demo", path)
        self.demo = module_from_spec(spec)
        spec.loader.exec_module(self.demo)
        # Use the same course even if an instructor tunes the demo distances.
        settings = mock.patch.multiple(self.demo, DRIVE_DISTANCE_MM=1000, GPS_SEARCH_EXTRA_MM=2000)
        settings.start()
        self.addCleanup(settings.stop)
        self.robot.system.start = mock.Mock()
        self.robot.odometry.reset = mock.Mock()
        self.robot.drive.set_velocity = mock.Mock()
        self.robot.drive.stop = mock.Mock()

    def drive(self, distances, gps_at=None):
        # Exhausting the readings fails immediately if the demo drives too far.
        samples = iter(distances)

        def update_pose(timeout):
            y = next(samples)
            if gps_at is not None and y >= gps_at:
                self.robot.gps._on_tag_detections(make_tag(self.mod, x_m=0, y_m=y / 1000))
            self.robot.odometry._on_kinematics(make_kinematics(self.mod, y=y))
            return True

        update_pose(0)
        self.robot.odometry.wait_for_pose_update = update_pose
        record = self.demo._Record()
        with mock.patch.object(self.demo.time, "sleep"):
            self.demo._drive_straight(self.robot, record)
        self.robot.drive.stop.assert_called_once_with()
        self.assertEqual(record.odom_y[-1], distances[-1])
        self.assertEqual(
            self.robot.drive.set_velocity.call_args_list,
            [mock.call(self.demo.DRIVE_SPEED_MM_S, 0.0)] * (len(distances) - 2),
        )

    def test_measures_drive_distance_from_first_gps_fix(self):
        self.drive([0, 100, 200, 1000, 1200], gps_at=200)

    def test_stops_at_search_limit_without_gps(self):
        self.drive([0, 100, 1000, 3000])


if __name__ == "__main__":
    unittest.main()
