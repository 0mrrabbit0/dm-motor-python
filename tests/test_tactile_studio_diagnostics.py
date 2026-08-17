import unittest

from apps.tactile_studio.backend.dm_gripper_studio.diagnostics import (
    summarize_opening_speed,
)


class TactileStudioDiagnosticsTests(unittest.TestCase):
    def test_summarizes_constant_opening_speed_in_percent_and_mm(self):
        # Five radians of calibrated travel, opened at 1 rad/s for five seconds.
        samples = [
            (index * 0.5, index * 10.0, 1.0)
            for index in range(11)
        ]

        result = summarize_opening_speed(samples, 5.0, 80.0)

        self.assertAlmostEqual(result["average_opening_speed_pct_s"], 20.0)
        self.assertAlmostEqual(result["central_average_opening_speed_pct_s"], 20.0)
        self.assertAlmostEqual(result["peak_motor_speed_rad_s"], 1.0)
        self.assertAlmostEqual(result["average_opening_speed_mm_s"], 16.0)

    def test_rejects_partial_stroke(self):
        with self.assertRaisesRegex(RuntimeError, "only 20.0%"):
            summarize_opening_speed(
                [(0.0, 0.0, 1.0), (0.5, 10.0, 1.0), (1.0, 20.0, 1.0)],
                5.0,
                None,
            )


if __name__ == "__main__":
    unittest.main()
