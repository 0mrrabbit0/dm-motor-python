import unittest

import numpy as np

from apps.tactile_studio.backend.dm_gripper_studio.simulation import SimulatedTactileSensor
from dm_gripper.core.tactile_models import TactileOutput
from dm_gripper.presentation.visualization import (
    FrameRateMeter,
    ResultantHistory,
    render_dashboard,
)


class TactileVisualizationTests(unittest.TestCase):
    def test_frame_rate_meter_uses_monotonic_interval(self):
        meter = FrameRateMeter(window=3)

        meter.update(1_000_000_000)
        meter.update(1_050_000_000)
        fps = meter.update(1_100_000_000)

        self.assertAlmostEqual(fps, 20.0)

    def test_raw_dashboard_has_stable_shape(self):
        with SimulatedTactileSensor("LEFT") as sensor:
            sample = sensor.read()

        dashboard = render_dashboard([sample], fps_by_sensor={"LEFT": 30.0})

        self.assertEqual(dashboard.shape, (940, 680, 3))
        self.assertEqual(dashboard.dtype, np.uint8)
        self.assertGreater(int(dashboard.max()), 0)

    def test_dual_inference_dashboard_renders_optional_outputs(self):
        factories = {
            TactileOutput.RECTIFY: lambda *_: np.zeros((40, 70, 3), dtype=np.uint8),
            TactileOutput.DEPTH: lambda *_: np.arange(40 * 70, dtype=np.float32).reshape(40, 70),
            TactileOutput.MARKER_2D: lambda *_: np.zeros((4, 7, 2), dtype=np.float32),
            TactileOutput.FORCE: lambda *_: np.ones((4, 7, 3), dtype=np.float32),
            TactileOutput.FORCE_RESULTANT: lambda *_: np.arange(6, dtype=np.float32),
        }
        with SimulatedTactileSensor("LEFT", output_factories=factories) as left:
            left_sample = left.read()
        with SimulatedTactileSensor("RIGHT", output_factories=factories) as right:
            right_sample = right.read()

        histories = {"LEFT": ResultantHistory(), "RIGHT": ResultantHistory()}
        histories["LEFT"].update(left_sample)
        histories["RIGHT"].update(right_sample)

        dashboard = render_dashboard(
            [left_sample, right_sample],
            histories_by_sensor=histories,
        )

        self.assertEqual(dashboard.shape, (940, 1360, 3))
        self.assertEqual(dashboard.dtype, np.uint8)

    def test_resultant_history_keeps_window_and_six_channels(self):
        history = ResultantHistory(duration_s=1.0, max_samples=10)
        factories = {
            TactileOutput.FORCE_RESULTANT: lambda frame_seq, _: np.arange(6, dtype=np.float32)
            + frame_seq,
        }
        with SimulatedTactileSensor(
            "LEFT",
            output_factories=factories,
            sensor_timestamp_step_s=0.6,
        ) as sensor:
            for _ in range(3):
                self.assertTrue(history.update(sensor.read()))

        relative_time, values = history.arrays()

        self.assertEqual(history.sample_count, 2)
        self.assertEqual(values.shape, (2, 6))
        np.testing.assert_allclose(relative_time, (-0.6, 0.0))

    def test_resultant_history_ignores_samples_without_resultant(self):
        history = ResultantHistory()
        with SimulatedTactileSensor("LEFT") as sensor:
            self.assertFalse(history.update(sensor.read()))
        self.assertEqual(history.sample_count, 0)

    def test_dashboard_rejects_unsupported_sensor_count(self):
        with self.assertRaises(ValueError):
            render_dashboard([])


if __name__ == "__main__":
    unittest.main()
