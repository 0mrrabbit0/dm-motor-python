import json
import tempfile
import unittest
from pathlib import Path

from dm_gripper.core.kinematics import (
    GripperCalibration,
    LeadScrewKinematics,
    MechanismType,
    RackAndPinionKinematics,
)
from dm_gripper.infrastructure.config.calibration import read_gripper_calibration
from dm_gripper.infrastructure.config.friction_model import load_lugre_model


class MechanismKinematicsTests(unittest.TestCase):
    def test_both_linear_mechanisms_use_their_own_calibrated_endpoints(self):
        rack = RackAndPinionKinematics(
            GripperCalibration(MechanismType.RACK_AND_PINION, 0.0, 8.0, 80.0)
        )
        screw = LeadScrewKinematics(
            GripperCalibration(MechanismType.LEAD_SCREW, 1.0, -3.0, 40.0)
        )

        self.assertEqual(rack.percent_to_motor_angle(25.0), 2.0)
        self.assertEqual(rack.motor_angle_to_millimeters(2.0), 20.0)
        self.assertEqual(screw.percent_to_motor_angle(50.0), -1.0)
        self.assertEqual(screw.motor_angle_to_percent(-1.0), 50.0)
        self.assertEqual(screw.closing_torque_to_motor_torque(0.2), 0.2)

    def test_calibration_requires_an_explicit_mechanism(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "calibration.json"
            path.write_text(
                json.dumps(
                    {
                        "schema_version": 1,
                        "angle_close": 0.0,
                        "angle_open": 4.0,
                        "stroke_mm": None,
                    }
                ),
                encoding="utf-8",
            )

            with self.assertRaisesRegex(ValueError, "mechanism"):
                read_gripper_calibration(str(path))

    def test_friction_model_cannot_cross_mechanism_boundaries(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "friction.json"
            path.write_text(
                json.dumps(
                    {
                        "schema_version": 1,
                        "mechanism": "lead_screw",
                        "model": "lugre",
                        "parameters": {
                            "fc": 0.1,
                            "fs": 0.15,
                            "vs": 0.3,
                            "sigma0": 1000.0,
                            "sigma1": 0.2,
                            "fv": 0.002,
                        },
                    }
                ),
                encoding="utf-8",
            )

            model = load_lugre_model(
                str(path), expected_mechanism=MechanismType.LEAD_SCREW
            )
            self.assertEqual(model.fc, 0.1)
            with self.assertRaisesRegex(ValueError, "expected rack_and_pinion"):
                load_lugre_model(
                    str(path), expected_mechanism=MechanismType.RACK_AND_PINION
                )


if __name__ == "__main__":
    unittest.main()
