import importlib.util
import unittest
from pathlib import Path


EXAMPLE = Path(__file__).resolve().parents[1] / "examples/gripper_demo.py"
SPEC = importlib.util.spec_from_file_location("gripper_demo", EXAMPLE)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(MODULE)


class GripperSpeedMeasurementTests(unittest.TestCase):
    def test_summarizes_feedback_velocity_in_gripper_units(self):
        # Ten percent every 0.1 s is a measured 100 %/s average. Motor
        # velocity of 4 rad/s over a 4 rad stroke is also 100 %/s.
        samples = [
            (index * 0.1, index * 10.0, 4.0 if 0 < index < 10 else 0.0)
            for index in range(11)
        ]

        result = MODULE._summarize_opening_speed(
            samples, angle_travel_rad=4.0, stroke_mm=50.0
        )

        self.assertAlmostEqual(result["average_opening_speed_pct_s"], 100.0)
        self.assertAlmostEqual(
            result["central_average_opening_speed_pct_s"], 100.0
        )
        self.assertAlmostEqual(result["p95_opening_speed_pct_s"], 100.0)
        self.assertAlmostEqual(result["peak_opening_speed_pct_s"], 100.0)
        self.assertAlmostEqual(result["peak_motor_speed_rad_s"], 4.0)
        self.assertAlmostEqual(result["peak_opening_speed_mm_s"], 50.0)

    def test_rejects_incomplete_stroke(self):
        samples = [(0.0, 0.0, 0.0), (0.1, 10.0, 1.0), (0.2, 20.0, 0.0)]

        with self.assertRaisesRegex(RuntimeError, "opening travel is only"):
            MODULE._summarize_opening_speed(samples, angle_travel_rad=4.0)

    def test_supports_a_negative_motor_opening_direction(self):
        samples = [
            (index * 0.1, index * 10.0, -4.0 if 0 < index < 10 else 0.0)
            for index in range(11)
        ]

        result = MODULE._summarize_opening_speed(
            samples, angle_travel_rad=-4.0
        )

        self.assertAlmostEqual(result["peak_opening_speed_pct_s"], 100.0)
        self.assertAlmostEqual(result["peak_motor_speed_rad_s"], 4.0)


if __name__ == "__main__":
    unittest.main()
