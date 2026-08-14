import importlib.util
import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np


EXAMPLE = Path(__file__).resolve().parents[1] / "examples/09_tactile_force_calibration.py"
SPEC = importlib.util.spec_from_file_location("tactile_force_calibration", EXAMPLE)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(MODULE)


class TactileForceCalibrationTests(unittest.TestCase):
    def test_default_self_calibration_uses_factory_scale_without_press(self):
        unloaded = np.asarray(
            [[0.01, -0.02, 0.03], [0.02, -0.01, 0.02], [0.0, -0.03, 0.04]]
        )
        depth = np.asarray([[0.0, -0.01, 0.01], [0.0, -0.02, 0.02]])

        result = MODULE._factory_calibration("LEFT", unloaded, depth)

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

        result = MODULE._calibration(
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

        result = MODULE._calibration(
            "LEFT", unloaded, loaded, depth, depth, 4.0
        )

        self.assertEqual(result["normal_axis"], 2)
        self.assertAlmostEqual(result["force_scale_n_per_raw"][2], 2.0)
        self.assertEqual(result["reference_force_n"], 4.0)

    def test_small_response_error_reports_measured_delta_and_noise(self):
        unloaded = np.zeros((30, 3))
        loaded = np.zeros((30, 3))
        depth = np.zeros((2, 3))

        with self.assertRaisesRegex(RuntimeError, "press response is too small"):
            MODULE._calibration(
                "LEFT", unloaded, loaded, depth, depth, None
            )

    def test_known_force_rejects_values_that_are_probably_grams(self):
        args = mock.Mock(
            known_force=4000.0,
            max_force=4.0,
            response_test=False,
        )
        with mock.patch.object(MODULE, "parse_args", return_value=args):
            with self.assertRaisesRegex(SystemExit, "measured in newtons, not grams"):
                MODULE.main()

    def test_default_main_writes_config_without_a_loaded_stage(self):
        baseline_force = np.zeros((30, 3))
        baseline_depth = np.zeros((30, 3))
        with tempfile.TemporaryDirectory() as temporary:
            output = Path(temporary) / "tactile_control.json"
            args = mock.Mock(
                left="LEFT",
                right="RIGHT",
                response_test=False,
                known_force=None,
                output=output,
                samples=30,
                verified_max_speed=5.0,
                max_force=4.0,
                overwrite=False,
            )
            left = mock.Mock()
            right = mock.Mock()
            reader = mock.Mock()
            with mock.patch.object(MODULE, "parse_args", return_value=args):
                with mock.patch.object(MODULE, "XenseSensor", side_effect=[left, right]):
                    with mock.patch.object(
                        MODULE, "SynchronizedTactileReader", return_value=reader
                    ):
                        with mock.patch.object(MODULE, "_confirm"):
                            with mock.patch.object(MODULE, "_warm_up"):
                                with mock.patch.object(
                                    MODULE,
                                    "_capture",
                                    return_value=(
                                        baseline_force,
                                        baseline_force,
                                        baseline_depth,
                                        baseline_depth,
                                    ),
                                ) as capture:
                                    MODULE.main()

            capture.assert_called_once_with(reader, 30)
            left.calibrate_no_contact.assert_called_once_with()
            right.calibrate_no_contact.assert_called_once_with()
            data = json.loads(output.read_text(encoding="utf-8"))
            self.assertTrue(data["left"]["validated"])
            self.assertTrue(data["right"]["normal_force_absolute"])

    def test_grasp_example_missing_config_fails_before_gripper_creation(self):
        grasp_path = EXAMPLE.with_name("08_tactile_force_position_grasp.py")
        spec = importlib.util.spec_from_file_location("tactile_grasp_example", grasp_path)
        module = importlib.util.module_from_spec(spec)
        assert spec.loader is not None
        spec.loader.exec_module(module)
        with tempfile.TemporaryDirectory() as temporary:
            missing = Path(temporary) / "missing.json"
            args = mock.Mock(
                config=str(missing),
                left="LEFT",
                right="RIGHT",
            )
            with mock.patch.object(module, "parse_args", return_value=args):
                with mock.patch.object(module, "Gripper") as gripper:
                    with self.assertRaises(SystemExit):
                        module.main()
                    gripper.assert_not_called()


if __name__ == "__main__":
    unittest.main()
