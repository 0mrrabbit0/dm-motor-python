import unittest

import numpy as np

from dm_gripper.application.tactile_calibration import (
    build_tactile_control_config,
    calibrate_sensor_response,
    factory_sensor_calibration,
)


class TactileForceCalibrationTests(unittest.TestCase):
    def test_default_self_calibration_uses_factory_scale_without_press(self):
        unloaded = np.asarray(
            [[0.01, -0.02, 0.03], [0.02, -0.01, 0.02], [0.0, -0.03, 0.04]]
        )
        depth = np.asarray([[0.0, -0.01, 0.01], [0.0, -0.02, 0.02]])

        result = factory_sensor_calibration("LEFT", unloaded, depth)

        self.assertEqual(result["normal_axis"], 2)
        self.assertEqual(result["force_scale_n_per_raw"], [1.0, 1.0, 1.0])
        self.assertTrue(result["normal_force_absolute"])
        self.assertEqual(
            result["calibration_method"], "xense_no_contact_factory_force"
        )

    def test_self_calibration_identifies_axis_sign_and_keeps_factory_scale(self):
        unloaded = np.asarray(
            [[1.0, -2.0, 0.5], [1.01, -2.01, 0.49], [0.99, -1.99, 0.51]]
        )
        loaded = unloaded + np.asarray([0.1, -2.0, 0.2])
        unloaded_depth = np.zeros((2, 3))
        loaded_depth = np.ones((2, 3))

        result = calibrate_sensor_response(
            "LEFT",
            unloaded,
            loaded,
            unloaded_depth,
            loaded_depth,
            None,
        )

        self.assertEqual(result["normal_axis"], 1)
        self.assertAlmostEqual(result["force_scale_n_per_raw"][1], -1.0)
        self.assertAlmostEqual(result["force_bias_raw"][0], 1.0)
        self.assertEqual(result["depth_sign"], 1.0)
        self.assertTrue(result["validated"])
        self.assertEqual(
            result["calibration_method"], "xense_no_contact_and_response_test"
        )

    def test_optional_known_load_refines_force_scale(self):
        unloaded = np.zeros((4, 3))
        loaded = unloaded + np.asarray([0.0, 0.0, 2.0])
        depth = np.zeros((2, 3))

        result = calibrate_sensor_response(
            "LEFT", unloaded, loaded, depth, depth, 4.0
        )

        self.assertEqual(result["normal_axis"], 2)
        self.assertAlmostEqual(result["force_scale_n_per_raw"][2], 2.0)
        self.assertEqual(result["reference_force_n"], 4.0)

    def test_small_response_error_reports_measured_delta_and_noise(self):
        unloaded = np.zeros((30, 3))
        loaded = np.zeros((30, 3))
        depth = np.zeros((2, 3))

        with self.assertRaisesRegex(RuntimeError, "按压响应不足"):
            calibrate_sensor_response(
                "LEFT", unloaded, loaded, depth, depth, None
            )

    def test_complete_config_contains_calibration_and_control_sections(self):
        force = np.zeros((30, 3))
        depth = np.zeros((30, 3))
        left = factory_sensor_calibration("LEFT", force, depth)
        right = factory_sensor_calibration("RIGHT", force, depth)

        config = build_tactile_control_config(left, right)

        self.assertEqual(config["left"]["serial_number"], "LEFT")
        self.assertEqual(config["right"]["serial_number"], "RIGHT")
        self.assertIn("runtime", config)
        self.assertIn("direct_force", config)

if __name__ == "__main__":
    unittest.main()
