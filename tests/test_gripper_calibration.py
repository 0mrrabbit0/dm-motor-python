import builtins
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from dm_motor.gripper import GripperController


class _Clock:
    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class _FakeDevice:
    """Minimal motor model with mechanical stops at -2 and +3 radians."""

    def __init__(self):
        self.position = 0.0
        self.zero_positions = []

    def enable(self, can_id):
        pass

    def disable(self, can_id):
        pass

    def control_mit(self, can_id, *, kp, kd, q, dq, tau):
        if tau < 0:
            self.position = max(-2.0, self.position - 0.1)
        elif tau > 0:
            self.position = min(3.0, self.position + 0.1)

    def get_feedback(self, mst_id):
        return {"q": self.position, "err": 1}

    def set_zero(self, can_id):
        self.zero_positions.append(self.position)

    def save_params(self, can_id):
        pass


class GripperCalibrationTests(unittest.TestCase):
    def test_external_calibration_rejects_zero_travel(self):
        device = _FakeDevice()
        controller = GripperController(device, can_id=1, mst_id=0x11)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "gripper_calibration.json"
            path.write_text(
                json.dumps(
                    {"angle_close": 0.0, "angle_open": 0.0, "stroke_mm": None}
                ),
                encoding="utf-8",
            )
            with self.assertRaisesRegex(ValueError, "travel must be non-zero"):
                controller.load_calibration(str(path))

    def test_external_calibration_accepts_unknown_mm_stroke(self):
        device = _FakeDevice()
        controller = GripperController(device, can_id=1, mst_id=0x11)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "gripper_calibration.json"
            path.write_text(
                json.dumps(
                    {"angle_close": 0.0, "angle_open": 7.5, "stroke_mm": None}
                ),
                encoding="utf-8",
            )
            controller.load_calibration(str(path))

        self.assertEqual(controller._angle_close, 0.0)
        self.assertEqual(controller._angle_open, 7.5)
        self.assertIsNone(controller._stroke_mm)

    def test_reseeks_closed_limit_before_setting_zero(self):
        clock = _Clock()
        device = _FakeDevice()
        controller = GripperController(device, can_id=1, mst_id=0x11)

        # Limit B is open, so reaching the closed stop requires a full-stroke
        # return move after the orientation prompt.
        with (
            patch("dm_motor.gripper.time.monotonic", clock.monotonic),
            patch("dm_motor.gripper.time.sleep", clock.sleep),
            patch.object(builtins, "input", side_effect=["o", ""]),
            patch.object(builtins, "print"),
        ):
            controller.calibrate_auto(
                calib_tau=0.4,
                stall_confirm_s=0.3,
                pos_change_threshold=0.01,
            )

        self.assertEqual(device.zero_positions, [-2.0])
        self.assertEqual(controller._angle_close, 0.0)
        self.assertAlmostEqual(controller._angle_open, 5.0)
        self.assertTrue(controller._calibrated)

    def test_accepts_noninteractive_answers_for_desktop_app(self):
        clock = _Clock()
        device = _FakeDevice()
        controller = GripperController(device, can_id=1, mst_id=0x11)

        with (
            patch("dm_motor.gripper.time.monotonic", clock.monotonic),
            patch("dm_motor.gripper.time.sleep", clock.sleep),
            patch.object(builtins, "input", side_effect=AssertionError("unexpected prompt")),
            patch.object(builtins, "print"),
        ):
            controller.calibrate_auto(limit_b_is_open=True, stroke_mm=82.5)

        self.assertEqual(device.zero_positions, [-2.0])
        self.assertAlmostEqual(controller._angle_open, 5.0)
        self.assertEqual(controller._stroke_mm, 82.5)

    def test_interactive_recalibration_keeps_previous_stroke_on_enter(self):
        clock = _Clock()
        device = _FakeDevice()
        controller = GripperController(device, can_id=1, mst_id=0x11)
        controller._stroke_mm = 51.0

        with (
            patch("dm_motor.gripper.time.monotonic", clock.monotonic),
            patch("dm_motor.gripper.time.sleep", clock.sleep),
            patch.object(builtins, "input", side_effect=["o", ""]),
            patch.object(builtins, "print"),
        ):
            controller.calibrate_auto()

        self.assertEqual(controller._stroke_mm, 51.0)

    def test_abort_callback_interrupts_limit_search(self):
        clock = _Clock()
        device = _FakeDevice()
        controller = GripperController(device, can_id=1, mst_id=0x11)
        checks = 0

        def abort_requested():
            nonlocal checks
            checks += 1
            return checks >= 4

        with (
            patch("dm_motor.gripper.time.monotonic", clock.monotonic),
            patch("dm_motor.gripper.time.sleep", clock.sleep),
            patch.object(builtins, "print"),
            self.assertRaisesRegex(RuntimeError, "calibration aborted"),
        ):
            controller.calibrate_auto(
                limit_b_is_open=True,
                stroke_mm=None,
                abort_requested=abort_requested,
            )

    def test_orientation_resolver_runs_after_reaching_limit_b(self):
        clock = _Clock()
        device = _FakeDevice()
        controller = GripperController(device, can_id=1, mst_id=0x11)
        positions_seen = []

        def resolve_orientation():
            positions_seen.append(device.position)
            return True

        with (
            patch("dm_motor.gripper.time.monotonic", clock.monotonic),
            patch("dm_motor.gripper.time.sleep", clock.sleep),
            patch.object(builtins, "input", side_effect=AssertionError("unexpected prompt")),
            patch.object(builtins, "print"),
        ):
            controller.calibrate_auto(
                stroke_mm=None,
                orientation_resolver=resolve_orientation,
            )

        self.assertEqual(positions_seen, [3.0])
        self.assertAlmostEqual(controller._angle_open, 5.0)


if __name__ == "__main__":
    unittest.main()
