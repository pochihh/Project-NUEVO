from dataclasses import replace
import unittest

from mujoco_nuevo_bridge.make_robot import robot_spec
from robot.profile import Wheel, load_profile


class ProfileModelTests(unittest.TestCase):
    def test_model_uses_profile_dimensions_and_optional_scanner(self):
        base = load_profile()
        drive = replace(base.drive, wheel_diameter_mm=82, wheel_spacing_mm=290,
                        left=Wheel(4, True), right=Wheel(3, False))
        for enabled in (True, False):
            lidar = replace(base.sensors.lidar, enabled=enabled, x_mm=45, y_mm=-15)
            profile = replace(base, drive=drive, sensors=replace(base.sensors, lidar=lidar))
            model = robot_spec(profile).compile()
            self.assertAlmostEqual(model.geom("left_wheel_geom").size[0], 0.041)
            self.assertAlmostEqual(model.geom("right_wheel_geom").pos[1], -0.145)
            self.assertEqual(model.nsensor, 362 if enabled else 2)
            if enabled:
                self.assertAlmostEqual(model.body("lidar_body").pos[0], 0.045)
                self.assertAlmostEqual(model.body("lidar_body").pos[1], -0.015)
