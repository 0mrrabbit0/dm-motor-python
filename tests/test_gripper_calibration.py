import builtins
import unittest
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


if __name__ == "__main__":
    unittest.main()
